#include "fc_input.h"
#include <string.h>
#include <stdio.h>
#include "esp_err.h"
#include "esp_cpu.h"
#include "esp_timer.h"
#include "esp_attr.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"   // v32.31：pollFcInput 里用 portENTER_CRITICAL（任务上下文）
#include "driver/gpio.h"
#include "soc/gpio_reg.h"

// 诊断开关：0 = 完全禁用 RX（不开中断、不接收）
#ifndef FC_INPUT_ENABLE
#define FC_INPUT_ENABLE 1
#endif

// ============================================================
// 飞控 LED 信号解码（GPIO 中断 + ISR 内忙等测宽）
//
// 为什么不用 RMT RX：ESP32-C3 的 RMT 每通道内存 48 符号、无 DMA，
// 45 颗一帧 1080 符号根本放不下。
//
// 原理：GPIO4 上升沿中断 → 屏蔽中断后忙等轮询电平，逐 bit 测高/低电平时长。
//   WS2812 800kHz：位周期 1250ns；0 码 高400/低850（高 < 低），1 码 高800/低450（高 > 低）
//
// ---- v32.29：从「绝对阈值」改成「同一位内 高 vs 低」+ 三类异常分类 ----
// v32.28 现场日志：`异常帧 0 · 残片 0 · 帧头丢 13bit` / `高位 262~1025ns` /
// `阈值 600ns` / `最长低位 1987ns`，用户仍报「灭灯区有弱光」「亮部光条里有杂色」。
// 三条结论：
//   ① 绝对阈值天生不靠谱：采集的测宽有系统性偏差（进/出轮询各少算几拍），
//      FC 那侧的高电平也未必是标准的 400/800。只要 0 码被抬高一点就越过阈值，
//      0 码立刻变成 1 —— 灭灯区发弱光。
//      → 改成判「这一位自己的高 与 低 谁长」：0 码恒 400<850、1 码恒 800>450。
//        两边共用同一个下降沿，测宽的**系统性偏差在比较中被抵消**；
//        FC 时钟整体偏快偏慢也不影响（占空比不变）。这才是 WS2812 解码的
//        标准判据，绝对阈值只留给「帧尾那一位」（它的低电平是帧间复位，不能用）。
//   ② 位周期是硬约束：一位的 (高+低) 一定约等于一个位周期。比半个周期还短
//      的跳变肯定是噪声振铃，直接丢，不再当成一位 —— 这就是「多出 13 bit
//      导致后面所有灯 24bit 分组整体错位 → 亮部杂色」的来源。
//   ③ 毛刺要分两种处理（旧版一律「累加到下一位」，那是错的）：
//      · 前一段低 <250ns → 一位被切开了，高电平要**并到上一位**（回退重判）
//      · 高 <200ns 且前后低都正常 → 边沿振铃，**整段丢弃**，不计位、不累加
// ============================================================

#define FC_GPIO_BIT       (1u << 4)   // GPIO4

// 160MHz 主频：1 cycle = 6.25ns
#define CYC_TO_NS(c)      ((uint32_t)(c) * 25u / 4u)

// v32.35【帧尾判定的时间常数，这条改小了 8 倍，是治「彩虹跑几分钟突然卡住又全灭」的关键】
//   老值 50µs（8000 cycle）。问题：中断只要判断不出「帧尾」，ISR 就得在那儿死等
//   50µs 才收工。现场日志 `残片 732220` —— 这七十多万次残片，每次都是 ISR
//   进来、抓到 1~23 个「位」、然后干等 50µs。732220 × 50µs ≈ 36 秒纯忙等，
//   而且这 36 秒里**全局中断是关着的**（主循环、WiFi、蓝牙全被按停）。
//   WS2812 位与位之间的低电平最长 850ns（这台飞控 925ns 周期时只有 700ns 左右），
//   所以「低电平超过 6.25µs」已经绝不可能是正常位间间隔 —— 要么帧尾，要么噪声。
//   6.25µs 足够把两种情况都识别出来，代价是忙等少 8 倍。
#define FC_TAIL_CYC       1000u
// 线被拉高（一直为高）的上限：25µs。真 1 码的高也只有 800ns 量级。
#define FC_HI_MAX_CYC     4000u
// 进中断时线还是高（上升沿之后 1~2µs 内进来的）：等它变低的上限 25µs → 7.5µs。
// 噪声尖峰拉高的时间极短，7.5µs 完全够；老值 25µs 等于每来一个噪声尖峰
// 就白等 25µs（WiFi 开着时 GPIO4 这根长线上一秒能有两三千个尖峰）。
#define FC_ENTRY_LOW_MAX_CYC  1200u
// 等「下一个上升沿」的上限：3µs。真数据位周期 1250ns，位间低最长 850ns ——
// 3µs 内一定会有下一个上升沿。等不到说明这次中断不是一帧的起点。
#define FC_ENTRY_RISE_CYC     480u
// 低电平短到物理上不可能（<150ns）。真 1 码的低通常 450ns，但有的飞控把
// T1H 拉到 1µs 时 T1L 只剩 250ns —— 阈值必须比它更小，否则每个 1 码都会被
// 当成「一位被切开」而合并掉，位数就少了、分组全错。150ns 只抓真正的毛刺。
#define FC_MIN_LOW_CYC        24u
// 高电平短到物理上不可能（<150ns，真 0 码短则 220ns）→ 边沿振铃，整段丢弃
#define FC_SPIKE_HI_CYC       24u
// 连续多少次「幽灵边沿、且一个真帧都没收到」就静默一下（防死机的最后一道闸）
// v32.35：300 次 / 静默 2 秒 → 150 次 / 静默 0.3 秒。
//   现场日志 `幽灵边沿 2812 · 静默 9` —— 9 × 300 = 2700，说明这道闸被噪声
//   触发了 9 次；每次静默 2 秒 = **灯带瞎 2 秒**（而且这期间画面是冻着的）。
//   0.3 秒足够让噪声风暴过去，肉眼几乎看不出来。
#define FC_GHOST_RUN_MAX      150u
#define FC_MUTE_CYC           48000000u   // 0.3s @160MHz
// 单帧捕获硬上限：5ms
#define FC_CAP_MAX_CYC    800000u
// 默认位周期：200 cycle = 1250ns（WS2812 标准）。之后按实测自适应
#define FC_PERIOD_NOM     200u

#define FC_MAX_BITS       (FC_MAX_LEDS * 24)

// ---------- 采集期间的中断屏蔽 ----------
static portMUX_TYPE s_capMux = portMUX_INITIALIZER_UNLOCKED;

// ---------- ISR 与主循环共享 ----------
// 采集开关。v32.29 起它不只是「省性能」，更是**输出与输入的互斥锁**：
// ISR 最长要屏蔽全部中断 1.3ms，而本板 WS2812 输出（RMT）没有 DMA，
// 靠中断每 80µs 续填一次 FIFO。两者撞上就是：RMT 断流 → 灯珠收到残帧 →
// 前面几颗是新的、后面还是旧的 → 亮部光条里出现杂色；撞狠了通道直接卡死
// → 灯带定格/全灭，只能重启。所以主循环必须「发完一帧才开采集，收到一帧就关采集」。
static volatile bool     s_active = false;
// bit 数组：1 字节存 1 位（1536 位 = 1.5KB）。
// 不用位压缩：毛刺合并要「回退上一位重判」，按位打包回退很别扭。
// v32.37【双缓冲 → 三缓冲，这是「纯色时个别灯随机亮/灭」最可能的真凶】
//   两缓冲时 s_wr 只有另一个可选：主循环正在读 s_bits[s_pub]，ISR 发布下一帧时
//   s_wr 正好翻回 s_pub —— 只要主循环取帧慢一拍（现场 12Hz 处理 / 飞控 20Hz 发送，
//   必然慢），ISR 就会在「主循环已关中断拷贝完之后」继续往同一块里写下一帧。
//   下一轮拷到的就是**半新半旧**：前半截是本帧、后半截是下一帧 —— 亮起来就是
//   一条灯带上一半颜色对、另一半乱跳，肉眼看着正是「各个灯随机亮」。
//   三缓冲后 ISR 永远跳过 s_pub 那一块，物理上不可能覆盖正在被读的帧。
static uint8_t           s_bits[3][FC_MAX_BITS];
static volatile uint16_t s_nbits[3];
static volatile uint8_t  s_wr = 0, s_pub = 0;
static volatile bool     s_frameReady = false;
// v32.38：上一帧的位流（只给「位差」统计用，1.5KB）。不可省成「比较相邻两块」——
// 三缓冲里另外两块什么时候被覆盖是不确定的，只有自己留一份才准。
static uint8_t           s_prevBits[FC_MAX_BITS];
static uint16_t          s_prevCnt = 0;

// ---------- v32.43【诊断用：高位直方图】----------
// 只为一件事：把「0 码高 / 1 码高」的真实分布画出来。
// v32.39~v32.42 四版都在猜阈值该放哪儿，可谁也没见过分布本身 ——
// 现场 `高位 237~868ns`（位周期 900ns）说明 0 码高被拉到了接近一整个周期，
// 如果两簇已经糊成一团，那任何阈值都判不准，问题在线上、不在判据。
// 8 cycle 一格 = 50ns，128 格覆盖 0~6400ns，打日志时合成 16 段（每段 100ns）。
#define FC_HIST_BINS   128
#define FC_HIST_SHIFT  3
static uint16_t          s_hist[FC_HIST_BINS];
// v32.39e：跨帧累计直方图 —— v32.39d 只看「最后一帧」，而现场证据（窗口高位最大
// 868ns vs 本帧直方图最高 599ns）指向「帧与帧不一样」：有的帧带数据、有的帧近乎
// 全黑，这正好解释灯带「跳变」。跨帧累计（读取时清零）就能看到 1 秒内全部帧的
// 1 码到底有没有、有多少。
static uint32_t          s_histWin[FC_HIST_BINS];
// v32.39e：本帧前 96 位的原始高电平宽度（cycle），RLE 打出来直接看波形结构 ——
// 纯红帧应当是 `5×16 11×8`（50ns 单位）循环：16 个 0 码 + 8 个 1 码。
// 如果打出来全是 5，就是线上真没有 1 码（BF/飞控侧没发出来）；如果 11 的段被
// 切碎/拉长，那是信号质量问题。
static uint16_t          s_dbgW[96];
static uint16_t          s_dbgN = 0;
// v32.39e：按「每帧 1 码个数」给帧分桶（0=黑帧<32 · 1=中间 32~200 · 2=数据帧>200）。
// 纯红时应几乎全是桶 2（42 颗 × 8 = 336）；若桶 0 也很多 = 帧在黑/数据之间交替。
static volatile uint32_t g_rxFb[3];
// v32.44：抓「飞控发颜色」的现行 —— 开机以来数据帧（≥32 个 1 码）的累计数，
// 以及最近一次出现的时刻。若用户在 BF 里做了任何一次有效设置，这里立刻 +1；
// 若一直是 0，则说明整个开机周期里飞控从没发过一行颜色数据，BF 侧保存链路没通。
volatile uint32_t g_rxDataFrames = 0;
volatile uint32_t g_rxLastDataMs = 0;

// 判别阈值（cycle）：v32.29 起只用于「帧尾那一位」（它的低电平是帧间复位，
// 不能拿高低比）。仍然按两簇均值的中点自适应，日志里当健康指标看。
static volatile uint32_t s_thrCyc = 96;      // 600ns
static volatile uint8_t  s_cal = 0;
// 位周期估计（cycle），按接受位的 (高+低) 均值平滑跟随
static volatile uint32_t s_periodCyc = FC_PERIOD_NOM;

// 1.0.04：本帧「判 0 / 判 1」的高电平均值 + 1 码个数（网页日志直接给结论用）
volatile uint32_t g_rxOnes = 0;     // 本帧 1 码个数（= 0 就是全黑帧）
volatile uint32_t g_rxOnesThr = 0;  // 1.0.05：同一帧「按阈值判」的 1 码个数（对照用）
volatile uint16_t g_rxH0Ns = 0;     // 本帧判为 0 的高电平均值（ns）
volatile uint16_t g_rxH1Ns = 0;     // 本帧判为 1 的高电平均值（ns，无 1 码时为 0）

// 本帧统计
static volatile uint32_t s_fHiMin, s_fHiMax, s_fLoMax;
static volatile uint32_t s_h0Sum, s_h0N, s_h1Sum, s_h1N;
static volatile uint32_t s_h1ThrN;  // 1.0.05：本帧按阈值判为 1 的位数（旁证）
static volatile uint32_t s_pSum, s_pN;

// ---- 通道顺序（v32.23）----
// 每个条目是「输出 r/g/b 分别取自原始第几字节」。
static const uint8_t s_orderMap[6][3] = {
    {1, 0, 2}, // 0 GRB（WS2812 标准）
    {0, 1, 2}, // 1 RGB
    {2, 0, 1}, // 2 BRG
    {0, 2, 1}, // 3 RBG
    {1, 2, 0}, // 4 GBR
    {2, 1, 0}, // 5 BGR
};
static const char* s_orderName[6] = {"GRB", "RGB", "BRG", "RBG", "GBR", "BGR"};
// 默认 5(BGR)：这台飞控 + 这条灯带实测只有 BGR 颜色才对。
static volatile uint8_t s_rxOrder = 5;

void fcSetRxOrder(int v) {
    if (v >= 0 && v < 6) s_rxOrder = (uint8_t)v;
}
int fcRxOrder() { return (int)s_rxOrder; }
const char* fcRxOrderName() { return s_orderName[(s_rxOrder < 6) ? s_rxOrder : 0]; }

// 诊断统计
volatile uint32_t g_rxFrames = 0;    // 已上屏的帧数
volatile uint32_t g_rxLastLeds = 0;
volatile uint32_t g_rxDone = 0;      // 进入 ISR 并开始采集的次数
volatile uint32_t g_rxSyms = 0;      // 累计 bit 数（保留）
volatile uint32_t g_rxDrop = 0;      // 线常高直接放弃的次数
volatile uint32_t g_rxFrameEnd = 0;  // 收完整帧的总次数
volatile uint32_t g_rxLedAtEnd = 0;  // 最近一帧解出的灯数（未对齐补偿）
volatile uint32_t g_rxSeen = 0;      // ISR 判定「一帧结束」的总次数
volatile uint32_t g_rxSkip = 0;      // 保留字段
volatile uint32_t g_rxBad = 0;       // 掺了毛刺/振铃的帧数（信号质量指标）
volatile uint32_t g_rxClamp = 0;     // 保留（旧日志用）
volatile uint32_t g_rxFrag = 0;      // 不足 1 颗灯 / 超长的残片，丢弃次数
volatile uint32_t g_rxShort = 0;     // v32.35：残片细分 —— 抓到的位不足 24（噪声碎片）
volatile uint32_t g_rxOver = 0;      // v32.35：残片细分 —— 位数超过缓冲（跨帧粘在一起）
volatile uint32_t g_rxDropBits = 0;  // 最近一帧 cnt%24（正常恒为 23，见文件头）
volatile uint32_t g_rxGhost = 0;     // 「不是帧起点」的中断次数
volatile uint32_t g_rxMute = 0;      // 因幽灵边沿太多而静默采集的次数
volatile uint32_t g_rxSpike = 0;     // v32.29：被丢弃的振铃毛刺（累计）
volatile uint32_t g_rxMerge = 0;     // v32.29：被合并的「切开位」（累计）
volatile uint32_t g_rxNear = 0;      // v32.29：判为 1 但离阈值很近的位（弱光嫌疑）
volatile uint32_t g_rxMisalign = 0;  // v32.33：帧内有断流/毛刺/合并的帧（颜色可能错位）
volatile uint32_t g_rxBits = 0;      // v32.29：最近一帧的原始 bit 数（cnt）
volatile uint32_t g_rxGap = 0;       // v32.33：最近一帧的断流位数
volatile uint32_t g_rxHaveMin = 0;   // v32.37：最近 100 帧「解出颗数」的最小值
volatile uint32_t g_rxHaveMax = 0;   // v32.37：最近 100 帧「解出颗数」的最大值
                                     //   两者差 >3 就说明帧头丢位在抖 → 图案会左右挪
volatile uint32_t g_rxGapMs = 0;     // v32.37：最近两帧之间的间隔（ms）
volatile uint32_t g_rxBitDiff = 0;   // v32.38：与上一帧（帧尾对齐）不同的位数
volatile uint32_t g_rxBitDiffMax = 0;// v32.39：峰值（自上次清零）
volatile uint32_t g_rxBitDiffN = 0;  // v32.39：位差 ≠ 0 的帧数（自上次清零）
static uint32_t s_haveN = 0, s_haveMin = 0, s_haveMax = 0;  // v32.37：颗数波动窗口
volatile uint16_t g_rxGapMaxNs = 0;  // v32.33：最近一帧最长的一位时长
volatile uint16_t g_rxHiMinNs = 0;
volatile uint16_t g_rxHiMaxNs = 0;
volatile uint16_t g_rxLoMaxNs = 0;
volatile uint16_t g_rxThrNs = 0;
volatile uint16_t g_rxCapUs = 0;
volatile uint16_t g_rxPeriodNs = 0;  // v32.29：实测位周期（ns）

static esp_err_t s_rxErr = ESP_OK;
static bool s_rxSwInit = false;

bool fcRxOk() { return s_rxSwInit; }
int  fcRxErr() { return (int)s_rxErr; }
// v32.39：峰值窗口复位（日志每 5 秒读走一次就清，下一窗口重新统计）
void fcRxBitDiffPeakClear() {
    g_rxBitDiffMax = 0;
    g_rxBitDiffN = 0;
}

void fcRxSetActive(bool on) { s_active = on; }
bool fcRxActive() { return s_active; }

// 1.0.03：读 GPIO4 的当前电平。输入常开上拉（fcInputInit 里配置），所以：
//   未接飞控（线悬空）→ 高；飞控在驱低（空闲/被 LEDLOW 压住）→ 低。
// 这是「没接飞控」和「接了但飞控不发数据」唯一可靠的区分手段。
bool fcRxLineHigh() { return gpio_get_level(GPIO_NUM_4) != 0; }

// ---------- 1.0.04：判 0/判 1 的阈值改成「看本帧高电平分布本身」 ----------
// 【为什么要改 —— 这是「开关逻辑已经对了、模式 0 却全黑」最可能的真凶】
//   v32.43 把阈值定成「45% × 位周期」。对标准 WS2812（0 码高 400/1250 = 32%，
//   1 码高 800/1250 = 64%）这是安全的。可这台飞控实测：位周期约 1250ns，
//   0 码高只有约 300ns（24%）、1 码高 550~600ns（44~48%）—— 整条信号的占空比
//   被压扁了（上升沿慢 / 分压 / 线容）。45% × 1250 = 562ns **正好压在 1 码簇中间**：
//   1 码被大批判成 0。
//   更糟的是它会**自我锁死**：1 码一旦被判成 0，本帧就只剩「0 码簇」；旧代码里
//   「两簇中点」那一路要求两簇各 ≥8 位才敢动阈值 → 阈值永远停在 562ns、1 码永远
//   是 0、帧内容永远是全黑。开关三态没问题，模式 0 却一直是黑的，就是这条链。
// 【现在怎么定】不看周期，只看本帧高电平的**分布本身**：扫 128 格直方图，
//   找出最大的那段「落空区间」（≥200ns），阈值放在区间正中 —— 两簇离多近、
//   占空比多扁都无所谓；1 码只占 0.8%（42 颗里 1 颗红）时也能切开。
//   找不到落空（只有一簇）时看这簇落在周期的哪半边：左半边 = 0 码簇
//   （阈值放到它上面 1.5 倍，给下一帧的 1 码留门），右半边 = 全 1 帧（取半周期）。
//   单簇也要动阈值 —— 这正是旧逻辑锁死的入口。
#define FC_HIST_BIN_CYC 8u   // 1 格 = 8 cycle = 50ns（与 s_hist 的 h>>3 对应）
static uint32_t IRAM_ATTR fcThrFromHist(uint32_t perCyc) {
    uint32_t total = 0;
    for (int i = 0; i < FC_HIST_BINS; i++) total += s_hist[i];
    if (total < 96) return s_thrCyc ? s_thrCyc : 96;   // 本帧位数太少：沿用上一帧
    uint32_t floorCnt = total / 200u;                  // 占比 <0.5% 的格子当噪声
    if (floorCnt < 2) floorCnt = 2;

    int first = -1, last = -1;
    for (int i = 0; i < FC_HIST_BINS; i++) {
        if (s_hist[i] >= floorCnt) { if (first < 0) first = i; last = i; }
    }
    if (first < 0) return s_thrCyc ? s_thrCyc : 96;

    // 找最大落空区间（左、右两侧都要有 ≥1% 的量，免得被一个孤立离群点骗走）
    uint32_t accBefore = 0, bestGap = 0, bestMid = 0;
    int prev = first;
    for (int i = first; i <= last; i++) {
        bool occ = (s_hist[i] >= floorCnt);
        if (occ && i > prev + 1) {
            uint32_t gap = (uint32_t)(i - prev);
            uint32_t right = total - accBefore - (uint32_t)s_hist[i];
            if (gap >= 4 && accBefore * 100u >= total && right * 100u >= total) {
                if (gap > bestGap) {
                    bestGap = gap;
                    bestMid = ((uint32_t)prev + (uint32_t)i) / 2u;
                }
            }
        }
        accBefore += (uint32_t)s_hist[i];
        if (occ) prev = i;
    }
    if (bestGap) {
        uint32_t t = bestMid * FC_HIST_BIN_CYC + FC_HIST_BIN_CYC / 2u;
        if (t >= 16 && t <= 176) return t;              // 100~1100ns 之外不采信
    }

    // 只有一簇（整帧同一种码）：按它离周期的位置判它是 0 码簇还是 1 码簇，
    // 把阈值往外挪 10% 周期 —— 0 码簇（偏左）往上让，1 码簇（偏右，全白帧）往下让。
    // 用「相对位置」而不是绝对值：这台飞控的占空比压得扁（0 码 24%、1 码 46%），
    // 按标准 WS2812 的 32%/64% 一刀切会把全白帧整帧判成黑。
    uint32_t mid = ((uint32_t)first + (uint32_t)last) / 2u * FC_HIST_BIN_CYC
                   + FC_HIST_BIN_CYC / 2u;
    uint32_t t = (mid < perCyc * 35u / 100u) ? (mid + perCyc / 10u)
                                            : (mid - perCyc / 10u);
    if (t < 32) t = 32;
    return t;
}

// ---------- 帧结束：对齐 → 发布 ----------
static inline void IRAM_ATTR fcEndFrame(uint16_t cnt, uint32_t t0,
                                        uint16_t nGap, uint32_t perMax, bool abnormal) {
    g_rxSeen = (uint32_t)(g_rxSeen + 1);
    uint32_t capUs = (uint32_t)((esp_cpu_get_cycle_count() - t0) * 25u / 4u / 1000u);

    // 残片（连一颗灯都没凑齐）不覆盖「本帧诊断」—— 帧间那些不是帧起点的中断
    // 会走到这里，把好帧的质量数据刷成 0。
    if (cnt < 24) {
        g_rxFrag = (uint32_t)(g_rxFrag + 1);
        g_rxShort = (uint32_t)(g_rxShort + 1);
        return;
    }
    if (cnt > FC_MAX_BITS) {          // 超长（>64 颗）：缓冲装不下，整帧丢
        g_rxFrag = (uint32_t)(g_rxFrag + 1);
        g_rxOver = (uint32_t)(g_rxOver + 1);
        return;
    }

    g_rxBits = (uint32_t)cnt;
    g_rxLedAtEnd = (uint32_t)(cnt / 24);
    g_rxDropBits = (uint32_t)(cnt % 24);
    // v32.37：记「最近 100 帧解出颗数的波动范围」。
    //   为什么非要这个数：帧头丢位的位数每帧都在变（1~3 颗），对齐只能按「帧尾」锚定，
    //   于是帧头那 1~3 颗每帧都要「保持上一帧」。波动 1 颗时看不出来，波动 5 颗以上
    //   就是一条会左右抽动的图案 —— 用户报的「各灯随机亮」有一半要从这里看。
    {
        uint32_t nl = (uint32_t)(cnt / 24);
        if (s_haveN == 0) { s_haveMin = nl; s_haveMax = nl; }
        if (nl < s_haveMin) s_haveMin = nl;
        if (nl > s_haveMax) s_haveMax = nl;
        if (++s_haveN >= 100) {
            g_rxHaveMin = s_haveMin;
            g_rxHaveMax = s_haveMax;
            s_haveN = 0;
        }
    }
    // v32.33：帧头丢多少位（cnt%24）是**正常现象**，不是错误 —— 中断永远赶不上
    // 帧头那一位，尾部对齐后前面少几颗由 pollFcInput 复制补回。v32.32 之前
    // 把它当「错位帧」，现场 3407 帧报了 3393 帧，纯属吓自己。
    // v32.33：只有「帧中间出问题」的帧才可能真的分组错位（前半段整体偏移）。
    // 断流 / 丢弃振铃 / 合并切开位，三者任一发生就计一帧 —— 这个数才驱动判断。
    if (abnormal) g_rxMisalign = (uint32_t)(g_rxMisalign + 1);
    g_rxGap = (uint32_t)nGap;
    g_rxGapMaxNs = (perMax * 25u / 4u > 0xFFFFu) ? 0xFFFFu : (uint16_t)CYC_TO_NS(perMax);
    g_rxCapUs = (uint16_t)((capUs > 0xFFFFu) ? 0xFFFFu : capUs);
    g_rxHiMinNs = (s_fHiMin > 2000) ? 0 : (uint16_t)CYC_TO_NS(s_fHiMin);
    g_rxHiMaxNs = (uint16_t)CYC_TO_NS(s_fHiMax);
    g_rxLoMaxNs = (uint16_t)CYC_TO_NS(s_fLoMax);

    // 位周期：本帧所有「接受位」的 (高+低) 平均 → 缓慢跟随。
    // 它不是判据（判据是「高 vs 低」），只用来识别「比半个周期还短」的噪声跳变。
    if (s_pN >= 16) {
        uint32_t p = s_pSum / s_pN;
        if (p > 100 && p < 400) {                     // 625~2500ns 才算像话
            s_periodCyc = (s_periodCyc * 7 + p) / 8;
            g_rxPeriodNs = (uint16_t)CYC_TO_NS(s_periodCyc);
        }
    }

    // 判别阈值：1.0.04 起由「本帧高电平分布的落空区间」决定，见 fcThrFromHist()。
    //   不再乘 3/4 平滑 —— 平滑会让错的阈值赖着不走，正是「全黑锁死」的帮凶。
    {
        uint32_t t = fcThrFromHist(s_periodCyc);
        if (t < 16) t = 16;
        s_thrCyc = t;
        s_cal = 1;
    }
    g_rxThrNs = (uint16_t)CYC_TO_NS(s_thrCyc);
    // 1.0.04：本帧的结论量 —— 1 码几个、两簇高电平均值。网页日志一眼定性：
    //   1 码 0 个 → 飞控真的在发全黑帧（内容问题，不是判据问题）；
    //   1 码有几百个 → 帧是彩色的，画面上却全黑，那就是映射/输出侧。
    g_rxOnes = (uint32_t)s_h1N;
    g_rxOnesThr = (uint32_t)s_h1ThrN;
    g_rxH0Ns = s_h0N ? (uint16_t)CYC_TO_NS(s_h0Sum / s_h0N) : 0;
    g_rxH1Ns = s_h1N ? (uint16_t)CYC_TO_NS(s_h1Sum / s_h1N) : 0;

    // ---------- v32.38：与上一帧的「位差」----------
    // 【为什么要这个数】现场已经做到：帧长稳定 42~42、临界位 0、毛刺 0、残片 0，
    //   可灯带上仍有「随机 1/3 颗稍暗」。这三类指标都只能证明「时序看着正常」，
    //   证明不了「判出来的位和上一帧一样」。而纯色静止时飞控发的就是同一帧，
    //   所以唯一可能的差别就是我们自己判反了某些位。
    //   一位判反 = 某颗灯某个通道的一个 bit 翻掉：落在高位（128）就是「暗一半」，
    //   落在低位是「几乎看不出来」。这正好对上现场症状，也能解释为什么
    //   「临界位」是 0 —— 判反的那种位，高/低差距仍然很大，一点都不「临界」。
    // 【怎么比】两帧帧头丢的位数不同（每帧 1~3 颗），所以只能**按帧尾对齐**：
    //   比较两帧的最后 m 位，m = min(本帧位数, 上帧位数)。帧尾永远对齐，这是唯一可靠锚点。
    {
        uint16_t m = (cnt < s_prevCnt) ? cnt : s_prevCnt;
        if (s_prevCnt > 0 && m > 0) {
            const uint8_t* curB  = s_bits[s_wr];
            const uint8_t* prevB = s_prevBits;
            uint32_t d = 0;
            for (uint16_t j = 0; j < m; j++) {
                if (curB[cnt - 1 - j] != prevB[s_prevCnt - 1 - j]) d++;
            }
            g_rxBitDiff = d;
            if (d > g_rxBitDiffMax) g_rxBitDiffMax = d;
            if (d > 0) g_rxBitDiffN = (uint32_t)(g_rxBitDiffN + 1);
        }
        memcpy(s_prevBits, s_bits[s_wr], cnt);
        s_prevCnt = cnt;
    }

    // 发布（三缓冲交换）
    s_nbits[s_wr] = cnt;
    s_pub = s_wr;
    // v32.37：挑下一块时**跳过 s_pub** —— ISR 永远不写主循环正在读的那一块。
    // 两缓冲版这里只是简单 ^1，绕不开「刚发布的那块」。
    uint8_t nw = (uint8_t)((s_wr + 1) % 3);
    if (nw == s_pub) nw = (uint8_t)((nw + 1) % 3);
    s_wr = nw;
    s_frameReady = true;
    g_rxFrameEnd = (uint32_t)(g_rxFrameEnd + 1);
}

// 进/出中断都必须清 GPIO 中断状态锁存：整帧的上千个上升沿都会把锁存位重新置起来
// （它只看 GPIO_PINn_INT_ENA，不受 CPU 全局中断使能影响）。任何一条返回路径留下
// 「已锁存未清除」，中断线就一直悬着 → CPU 反复重入 ISR → 主循环/WiFi 全饿死。
#define FC_IRQ_CLEAR()   REG_WRITE(GPIO_STATUS_W1TC_REG, FC_GPIO_BIT)

static volatile uint16_t s_ghostRun = 0;
static volatile uint32_t s_muteUntilCyc = 0;
// v32.34【现场真凶 —— 必须用独立标志，不能用 0 当哨兵】
//   旧写法：return (int32_t)(cycle - s_muteUntilCyc) < 0;
//   而 s_muteUntilCyc 平时是 0（上电初值 / fcRxReset 里也清 0）。
//   cycle 是 32 位、160MHz，2^31 拍 = **13.42 秒**：
//     开机 0~13.4s   cycle-0 正数 → 不静默（正常收帧）
//     13.4~26.8s     cycle-0 最高位为 1 → (int32_t) 变负数 → **一直静默**
//     之后每次计数器越过 2^31 都静默 13.4 秒
//   现场表现完全对上：跑十几秒灯全灭，过十几秒自己又亮；
//   日志里「飞控静默 13s」「窗口超时 36」（13.4s ÷ 400ms 开窗周期 ≈ 33 次）、
//   「自愈 5」（13s ÷ 2s ≈ 6 次）三个数全对得上。
//   现在只在真的置了静默时才比对时间，且到点自动清零。
static volatile bool s_muteOn = false;
static inline bool IRAM_ATTR fcMuted(void) {
    if (!s_muteOn) return false;
    if ((int32_t)(esp_cpu_get_cycle_count() - s_muteUntilCyc) < 0) return true;
    s_muteOn = false;          // 静默到期：清掉，别再算
    return false;
}

// ---------- GPIO 上升沿中断：一次中断收完整帧 ----------
static void IRAM_ATTR fcRiseIsr(void* arg) {
    (void)arg;
    FC_IRQ_CLEAR();             // ① 先清锁存
    if (!s_active) return;      // 输出优先：没开采集时立刻走开（不动中断、不占 CPU）
    if (fcMuted()) return;      // 风暴静默期

    portENTER_CRITICAL_ISR(&s_capMux);
    uint32_t t0 = esp_cpu_get_cycle_count();

    // ②-a：进中断时线一般还是高的（上升沿之后 1~2µs），等它变低
    uint32_t t = t0;
    while ((REG_READ(GPIO_IN_REG) & FC_GPIO_BIT) != 0) {
        if (esp_cpu_get_cycle_count() - t > FC_ENTRY_LOW_MAX_CYC) {
            g_rxDrop = (uint32_t)(g_rxDrop + 1);   // 线常高：飞控没在发
            portEXIT_CRITICAL_ISR(&s_capMux);
            return;
        }
    }
    // ②-b：等下一个上升沿 = 本帧第一个「能测准」的位起点。
    // 中断延迟有 1~2µs（不止一位），进中断那一位的宽度已经被截短，不要它。
    uint32_t tLowLast = esp_cpu_get_cycle_count();
    while ((REG_READ(GPIO_IN_REG) & FC_GPIO_BIT) == 0) {
        tLowLast = esp_cpu_get_cycle_count();
        if (tLowLast - t > FC_ENTRY_RISE_CYC) {
            g_rxGhost = (uint32_t)(g_rxGhost + 1);
            if (++s_ghostRun >= FC_GHOST_RUN_MAX) {
                s_ghostRun = 0;
                g_rxMute = (uint32_t)(g_rxMute + 1);
                s_muteUntilCyc = esp_cpu_get_cycle_count() + FC_MUTE_CYC;
                s_muteOn = true;   // v32.34：先定截止时间，再置标志
            }
            portEXIT_CRITICAL_ISR(&s_capMux);
            return;
        }
    }
    uint32_t tRise = (tLowLast + esp_cpu_get_cycle_count()) / 2u;

    // 复位本帧统计
    uint8_t* bp = s_bits[s_wr];
    uint16_t cnt = 0;
    s_fHiMin = 0xFFFFFFFFu;
    s_fHiMax = 0;
    s_fLoMax = 0;
    s_h0Sum = 0; s_h0N = 0; s_h1Sum = 0; s_h1N = 0; s_h1ThrN = 0;
    s_pSum = 0; s_pN = 0;
    s_dbgN = 0;                              // v32.39e：本帧位宽采样从头来
    memset(s_hist, 0, sizeof(s_hist));      // v32.43 诊断：本帧高位直方图
    uint16_t glitch = 0;
    uint16_t nSpike = 0, nMerge = 0, nNear = 0;
    uint16_t nGap = 0;          // v32.33：本帧断流位数
    uint32_t perMax = 0;        // v32.33：本帧最长的一位（暴露断流）
    uint32_t pendHi = 0;        // 跨「被切开」段累计的高电平（还没成形的一位）
    uint32_t pLocal = s_periodCyc;  // 本帧的位周期跟踪（只用最近几个位，跟得上变化）
    g_rxDone = (uint32_t)(g_rxDone + 1);

    for (;;) {
        // ---- 高电平段：边沿时刻取「最后一次仍为高」与「第一次读到低」的中点 ----
        uint32_t tHiLast = tRise;
        while ((REG_READ(GPIO_IN_REG) & FC_GPIO_BIT) != 0) {
            tHiLast = esp_cpu_get_cycle_count();
            if (tHiLast - tRise > FC_HI_MAX_CYC) goto cap_done;  // 线被拉高：异常收尾
        }
        uint32_t tFall = (tHiLast + esp_cpu_get_cycle_count()) / 2u;
        uint32_t hi = tFall - tRise;
        if (tFall - t0 > FC_CAP_MAX_CYC) goto cap_done;       // 整帧硬上限

        // v32.35【噪声碎片就地掐掉】一帧的第一位，高电平必然 ≥ 220ns（0 码）。
        // 进来时如果第一位的高短于 150ns，这只可能是射频噪声尖峰（WiFi 开到
        // AP 模式后 GPIO4 这根长线上尖峰很多）。老代码会接着往下等「帧尾」，
        // 每个尖峰白等 50µs；现在立刻走人，代价不到 1µs。
        if (cnt == 0 && pendHi == 0 && hi < FC_SPIKE_HI_CYC) {
            // 不计入「毛刺/异常帧」—— 那是帧内质量指标，被噪声灌满就没意义了。
            // 它会计进「残片（短）」，日志里一眼能看出噪声有多吵。
            goto cap_done;
        }

        // ---- 低电平段：等到下一个上升沿；超过 FC_TAIL_CYC(6.25µs) 就是帧尾 ----
        bool tail = false;
        uint32_t tLowEnd = tFall;
        while ((REG_READ(GPIO_IN_REG) & FC_GPIO_BIT) == 0) {
            tLowEnd = esp_cpu_get_cycle_count();
            if (tLowEnd - tFall > FC_TAIL_CYC) { tail = true; break; }
        }
        uint32_t lo = tLowEnd - tFall;

        // ---- 低位短到物理上不可能（<250ns，真 1 码的低也有 450ns）----
        // 说明一位被毛刺切成了两段：先攒着高电平，等它真正结束再判。
        // 这里绝不能拿这个假的「低」去判高低 —— 那样每一位都会被判成 1。
        if (!tail && lo < FC_MIN_LOW_CYC) {
            pendHi += hi;
            nMerge++; glitch = 1;
            tRise = (tLowEnd + esp_cpu_get_cycle_count()) / 2u;
            continue;
        }

        uint32_t h = pendHi + hi;
        pendHi = 0;

        // ---- 这一位是噪声吗？----
        // 高 <150ns：边沿振铃，整段丢弃（真 0 码也在 220ns 以上）
        // (高+低) < 1/3 位周期：不是数据位
        bool noise = (h < FC_SPIKE_HI_CYC) ||
                     (!tail && (h + lo) * 3u < pLocal);
        if (noise) {
            nSpike++; glitch = 1;
        } else {
            // ---- 正常一位：判 0 / 1 ----
            // v32.33【判据改良 —— 治「紫色光条前后出现蓝红分离」】
            //   现场日志：位周期只有 925ns（不是 WS2812 标准的 1250），
            //   0 码高/低 = 225 / 700，1 码 = 643 / 282。
            //   「高 > 低」在位周期接近 1250 时余量很大，但到 925ns 时 0 码只差
            //   125ns —— 一有干扰就翻，翻一个位就是一颗灯的某个通道错值：
            //   紫色（R+B）会掉一个通道变成纯蓝 / 纯红，而且相邻灯珠成片出现，
            //   看起来就是「亮部前后蓝红分离」。日志里「临界位 219560」就是它。
            //
            //   改成两判据并用：
            //     · byThr ：高位 > 自适应阈值（本帧 0 簇均值 与 1 簇均值 的中点）。
            //               它是**统计值**，几百个位一起算出来的，单点抖动翻不动它，
            //               而且两簇均值都出自同一套测量，系统偏差自动抵消。
            //     · byDuty：高 > 低。标准 WS2812 判法，不需要任何先验，冷启动用它。
            //   两者一致直接采信；不一致时信 byThr，并记一次真正的「临界位」。
            // ---- 1.0.05：判 0/1 **只信占空比**（h > lo），阈值退出判决 ----
            // 【为什么退回占空比】
            //   现场事实：v32.39 用「高 vs 低」能出正确红色，而从 v32.40 起每一版都
            //   只是改了**阈值怎么算**（空隙法 / 位置守卫 / 2 均值 / 42% / 45% 周期 /
            //   1.0.04 的直方图落空区间），然后全黑。也就是说：这台飞控上占空比判据
            //   本来就是对的，**出问题的每一次都是阈值**。
            //   阈值有个致命性质：它一旦偏高，全帧 1 码都被判成 0 → 本帧只剩 0 码簇
            //   → 下一帧的统计又只看到 0 码簇 → 阈值更高。这是个正反馈，自我锁死。
            //   占空比没有这个性质：每一位只看自己的高和低，彼此无关，不存在反馈。
            //   而且它是 WS2812 的物理定义（0 码 T0H<T0L、1 码 T1H>T1L），
            //   两个边沿共用同一套测量偏差，比较时自动抵消。
            //   唯一例外是帧尾那一位：它的「低」是帧间 reset，必须用阈值。
            bool one;
            bool byDuty = (h > lo);
            if (tail) {
                one = (h > s_thrCyc);          // 帧尾：低电平是 reset，只能看阈值
            } else {
                one = byDuty;
                if (s_cal) {
                    // 阈值只当旁证留下来（日志里的「临界位」），不再决定任何一位。
                    if (byDuty != (h > s_thrCyc)) nNear++;
                }
            }
            // 1.0.05：另存一份「按阈值判」的 1 码数，只用于诊断对照。
            //   两者一起打日志，一眼就能看出是「判据」问题还是「信号」问题。
            if (h > s_thrCyc) s_h1ThrN++;
            if (cnt < FC_MAX_BITS) bp[cnt] = (uint8_t)one;
            cnt++;
            if ((h >> FC_HIST_SHIFT) < FC_HIST_BINS) {   // v32.43 诊断
                s_hist[h >> FC_HIST_SHIFT]++;            // 本帧
                s_histWin[h >> FC_HIST_SHIFT]++;         // v32.39e：跨帧累计
            }
            if (s_dbgN < 96) s_dbgW[s_dbgN++] = (uint16_t)h;   // v32.39e：前 96 位原始位宽
            if (h > s_fHiMax) s_fHiMax = h;
            if (h < s_fHiMin) s_fHiMin = h;
            if (lo > s_fLoMax) s_fLoMax = lo;
            if (one) { s_h1Sum += h; s_h1N++; }
            else     { s_h0Sum += h; s_h0N++; }
            if (!tail) {
                uint32_t per = h + lo;
                s_pSum += per; s_pN++;
                pLocal = (pLocal * 3u + per) / 4u;
                if (per > perMax) perMax = per;
                // v32.33：一位的时长超过两个位周期 = 帧中间断流（线被干扰瞬间断过），
                // 这之后的分组就整体偏了 —— 断流是「颜色错位」唯一可靠的信号。
                if (per > s_periodCyc * 2u) nGap++;
            }
        }

        if (tail) break;
        tRise = (tLowEnd + esp_cpu_get_cycle_count()) / 2u;
    }

cap_done:
    if (glitch) g_rxBad = (uint32_t)(g_rxBad + 1);
    // v32.39e：本帧按 1 码个数分桶（s_h1N 此刻就是本帧 1 码数）
    {
        uint32_t ones = (uint32_t)s_h1N;
        g_rxFb[(ones < 32) ? 0 : ((ones <= 200) ? 1 : 2)] =
            (uint32_t)(g_rxFb[(ones < 32) ? 0 : ((ones <= 200) ? 1 : 2)] + 1);
        if (ones >= 32) {                       // v32.44：抓到一帧有颜色的
            g_rxDataFrames = (uint32_t)(g_rxDataFrames + 1);
            g_rxLastDataMs = (uint32_t)(esp_timer_get_time() / 1000LL);
        }
    }
    g_rxSpike = (uint32_t)(g_rxSpike + nSpike);
    g_rxMerge = (uint32_t)(g_rxMerge + nMerge);
    g_rxNear  = (uint32_t)(g_rxNear + nNear);
    fcEndFrame(cnt, t0, nGap, perMax, (glitch != 0) || (nGap != 0));
    if (cnt >= 24) s_ghostRun = 0;
    FC_IRQ_CLEAR();
    portEXIT_CRITICAL_ISR(&s_capMux);
}

// ---------- 从 bit 数组取第 i 颗灯 ----------
static inline void fcGetLed(const uint8_t* base, uint16_t start, int i, uint8_t raw[3]) {
    uint32_t v = 0;
    int b0 = (int)start + i * 24;
    for (int b = 0; b < 24; b++) v = (v << 1) | (uint32_t)base[b0 + b];
    raw[0] = (uint8_t)(v >> 16);
    raw[1] = (uint8_t)(v >> 8);
    raw[2] = (uint8_t)v;
}

// ---------- 初始化 ----------
void fcInputInit() {
#if FC_INPUT_ENABLE == 0
    printf("[RX] DISABLED (FC_INPUT_ENABLE=0)\n");
    return;
#endif
    s_rxErr = ESP_OK;
    // 上拉：未接飞控时 GPIO4 为高电平 → 无上升沿 → 中断安静，无风暴
    gpio_config_t cfg = {};
    cfg.pin_bit_mask = (1ULL << 4);
    cfg.mode = GPIO_MODE_INPUT;
    cfg.pull_up_en = GPIO_PULLUP_ENABLE;
    cfg.pull_down_en = GPIO_PULLDOWN_DISABLE;
    cfg.intr_type = GPIO_INTR_POSEDGE;
    gpio_config(&cfg);

    esp_err_t e = gpio_install_isr_service(0); // 全工程唯一 ISR 服务
    if (e != ESP_OK && e != ESP_ERR_INVALID_STATE) {
        s_rxErr = e;
        return;
    }
    e = gpio_isr_handler_add(GPIO_NUM_4, fcRiseIsr, NULL);
    if (e != ESP_OK) {
        s_rxErr = e;
        return;
    }
    g_rxThrNs = (uint16_t)CYC_TO_NS(s_thrCyc);
    g_rxPeriodNs = (uint16_t)CYC_TO_NS(s_periodCyc);
    s_rxSwInit = true;
}

// ---------- 自愈：把采集状态清干净（收到帧卡死时调用） ----------
// v32.31【重要】这里原来是 gpio_isr_handler_remove() + gpio_isr_handler_add()，
// 而 gpio_isr_handler_add 在 handler 已存在时返回 ESP_ERR_INVALID_STATE ——
// 返回值根本没检查。一旦 remove 成功、add 失败，GPIO 中断就彻底没了，
// **只有重启 ESP32 才能恢复**，而且飞控那边重启完全没用 —— 现场
// 「灯全灭、BF 重启无效、ESP32 重启就好、有时几分钟自己又活」就是它。
// 另一个问题：remove/add 每次都要重新分配中断，ISR 延迟抖动 → 采到错帧。
//
// 现在不碰中断了：采集开关 s_active 只是一个标志，ISR 每进来先看它，
// GPIO 中断从头到尾一直是开着的，所以「重挂中断」这件事根本不需要做。
void fcRxReset() {
    FC_IRQ_CLEAR();              // 清掉可能悬着的锁存，保证下次上升沿能进来
    // v32.32：幂等补挂 —— handler 已经在时 gpio_isr_handler_add 返回
    // ESP_ERR_INVALID_STATE（无害，不破坏任何东西）；只有真的丢了才会装上。
    // v32.31 的问题是先 remove 再 add，add 失败就永久没中断；这里不 remove。
    gpio_isr_handler_add(GPIO_NUM_4, fcRiseIsr, NULL);
    // v32.33【关键兜底】gpio_isr_handler_add 在 handler 已存在时是**直接返回**
    // （ESP_ERR_INVALID_STATE），它**不会**重新打开 GPIO 的边沿中断使能位。
    // 也就是说：只要 INT_ENA 被谁清过一次（重配引脚、驱动内部操作、异常现场），
    // 上面这行 add 就是空转 —— 中断永远不来，飞控信号一帧也收不到，
    // 表现就是「灯全灭、BF 重启无效、只有 ESP32 重启才好」。
    // gpio_intr_disable/enable 直接写使能位，幂等、不碰 handler 注册表，
    // 每 2 秒兜一次，代价只有两条寄存器写。
    gpio_intr_disable(GPIO_NUM_4);
    gpio_intr_enable(GPIO_NUM_4);
    // v32.33【竞态】这里原来还要把 s_wr / s_pub / s_nbits 全清 0，可它每 2 秒
    // 就被主循环调用一次，而 ISR 可能正在写 s_bits[s_wr] —— 清了反而让
    // 「边采边写」更乱（表现为偶发整条灯带颜色跳一下）。缓冲交给双缓冲自己
    // 翻转就行，这里只清「静默 / 校准」这类纯状态量。
    s_ghostRun = 0;
    s_muteOn = false;            // v32.34：清静默要用标志，光清时间戳没用
    s_muteUntilCyc = 0;
    s_cal = 0;
    s_periodCyc = FC_PERIOD_NOM;
    // v32.38：位差基准也作废。保留旧帧去比对「复位后的第一帧」没有意义，
    // 只会凭空报出上千个位差，把现场判断带偏。
    s_prevCnt = 0;
    g_rxBitDiff = 0;
}

// ---------- 轮询：取完整帧 ----------
bool pollFcInput(FcFrame* out) {
#if FC_INPUT_ENABLE == 0
    (void)out;
    return false;
#endif
    if (!s_frameReady) return false;
    uint8_t p = s_pub;                       // 锁定缓冲：ISR 永远不会写这一块（三缓冲）
    uint16_t cnt = s_nbits[p];
    s_frameReady = false;
    if (cnt < 24) return false;

    // 帧头丢掉的 bit 数 = cnt % 24，让分组终点正好落在帧尾。
    // 飞控发 N 颗、我们丢了前 k 位，cnt = 24N-k，所以 cnt%24 = 24-k 就是
    // 「飞控第 0 颗没被采全的那一小段」的长度。
    // 1.0.05【这正是「BF 设 16 颗、灯带只亮 15 颗」的唯一原因】
    //   旧代码把这段残位**整段扔掉**，于是第 0 颗整颗消失：cnt=384-2=382，
    //   start=22，扔 22 位 → 只剩 360 位 = 正好 15 颗。
    //   可那 22 位本来就是第 0 颗的**低 22 位**（缺的只是最高 2 位），
    //   左移补零就能还原 —— 红色（GRB 里 G=0x00）更是分毫不差，
    //   因为缺的最高位本来就在 G 通道 0 值的最上面。
    //   现在：start>0 时把残位补齐当成第 0 颗交出去，颗数就对了。
    uint16_t start = (uint16_t)(cnt % 24);
    if (start >= cnt) return false;
    const uint8_t* base = s_bits[p];
    const uint8_t* m = s_orderMap[(s_rxOrder < 6) ? s_rxOrder : 0];
    int n = (int)((cnt - start) / 24);
    int cap = (start > 0) ? (FC_MAX_LEDS - 1) : FC_MAX_LEDS;
    if (n > cap) n = cap;

    // v32.31【竞态】三缓冲 + 取帧期间短关中断（约 5~10µs），读完再放开。
    portENTER_CRITICAL(&s_capMux);
    int outN = 0;
    if (start > 0) {
        uint32_t v = 0;
        for (uint16_t b = 0; b < start; b++) v = (v << 1) | (uint32_t)base[b];
        v <<= (24u - start);
        uint8_t raw[3] = { (uint8_t)(v >> 16), (uint8_t)(v >> 8), (uint8_t)v };
        out->leds[0].r = raw[m[0]];
        out->leds[0].g = raw[m[1]];
        out->leds[0].b = raw[m[2]];
        outN = 1;
    }
    for (int i = 0; i < n; i++) {
        uint8_t raw[3];
        fcGetLed(base, start, i, raw);
        out->leds[outN + i].r = raw[m[0]];
        out->leds[outN + i].g = raw[m[1]];
        out->leds[outN + i].b = raw[m[2]];
    }
    // v32.37：拷贝完再对一次「块号 + 位数」。三缓冲理论上已不会变，
    // 但这里几乎零成本，是「半新半旧帧」最后一道闸。
    bool ok = (p == s_pub) && (cnt == s_nbits[p]);
    portEXIT_CRITICAL(&s_capMux);

    // v32.37【删掉「帧头补一颗 = 复制第 1 颗」】
    //   旧代码在 start>0 时把整帧右移一颗、再把第 0 颗复制成第 1 颗。可
    //   mapFcToStrip 里已经有 `off = 峰值 - 本帧` 做同样的补偿 —— 两处都补，
    //   等于补了两次：图案整体反向平移一颗。
    //   1.0.05 的补法是**用真实残位还原**，不是复制邻居，所以不会重复补偿。
    if (!ok) return false;

    out->count = outN + n;
    // v32.37：帧间隔。飞控连续两帧的正常间隔是 20~50ms；如果这个数掉到 1~2ms，
    // 说明「两帧被当成一帧采」（帧间低电平没超过帧尾判据）—— 那种帧前后半截来自
    // 不同时刻，亮起来就是一半对一半乱。
    {
        static int64_t s_lastUs = 0;
        int64_t nowUs = esp_timer_get_time();
        if (s_lastUs > 0 && nowUs > s_lastUs) g_rxGapMs = (uint32_t)((nowUs - s_lastUs) / 1000);
        s_lastUs = nowUs;
    }
    if (out->count > 0) {
        g_rxFrames = (uint32_t)(g_rxFrames + 1);
        g_rxLastLeds = (uint32_t)out->count;
    }
    return out->count > 0;
}

// ---------- 诊断：把最近一帧**帧尾**几颗灯的原始字节打成十六进制 ----------
// v32.37：从「前 4 颗」改成「**后 4 颗**」。
//   帧头每帧都会被中断延迟吃掉几颗，帧尾才是唯一可靠的锚点 —— 拿前几颗当基准
//   看对齐方向，本身就是在看一个不确定的东西（现场那条 `000000 ×4` 就是这么来的）。
//   另外这里也补上临界区：以前直接读 s_bits[s_pub]，ISR 可能正在写同一块，
//   读出来的「原始字节」其实半新半旧，误导了好几轮排查。
void fcRxHeadHex(char* buf, int buflen) {
    if (buf == NULL || buflen < 4) return;
    buf[0] = '\0';
    if (g_rxFrameEnd == 0) {
        snprintf(buf, (size_t)buflen, "-");
        return;
    }
    uint8_t raw[4][3];
    int got = 0;
    uint8_t p = s_pub;
    uint16_t cnt = s_nbits[p];
    portENTER_CRITICAL(&s_capMux);
    uint16_t start = (uint16_t)(cnt % 24);
    int n = (cnt >= 24 && start < cnt) ? (int)((cnt - start) / 24) : 0;
    int from = (n > 4) ? n - 4 : 0;
    for (int i = from; i < n && got < 4; i++, got++) {
        fcGetLed(s_bits[p], start, i, raw[got]);
    }
    portEXIT_CRITICAL(&s_capMux);

    int pos = 0;
    for (int i = 0; i < got && pos < buflen - 10; i++) {
        pos += snprintf(buf + pos, (size_t)(buflen - pos), "%02X%02X%02X ",
                        raw[i][0], raw[i][1], raw[i][2]);
    }
    if (pos > 0 && buf[pos - 1] == ' ') buf[pos - 1] = '\0';
    if (pos == 0) snprintf(buf, (size_t)buflen, "-");
}

// ---------- v32.43 诊断①：最近一帧**前 8 颗**灯的 RGB（已按色序映射）----------
// 为什么要前 8 颗：帧头对齐是有疑问的地方（每帧丢几位未知），前几颗最能暴露
// 「整帧平移」；而「白/青/黄」这类颜色说明某些通道多出了 1，看一眼十六进制就分得清：
//   · 每颗都是 FF0000（蓝绿为零）        → 解码干净，问题在灯珠侧（3.3V 电平/锁存）
//   · 出现 FFFFFF / 00FFFF 这类           → 0 码被判成 1（B/G 通道混进 1）
//   · 每颗都是 FF8000 / 7FFF00 这类渐变    → 整帧平移（帧头位数算错），不是判错
void fcRxFrontHex(char* buf, int buflen) {
    if (buf == NULL || buflen < 4) return;
    buf[0] = '\0';
    if (g_rxFrameEnd == 0) { snprintf(buf, (size_t)buflen, "-"); return; }
    uint8_t raw[8][3];
    int got = 0;
    uint8_t p = s_pub;
    uint16_t cnt = s_nbits[p];
    const uint8_t* m = s_orderMap[(s_rxOrder < 6) ? s_rxOrder : 0];
    portENTER_CRITICAL(&s_capMux);
    uint16_t start = (uint16_t)(cnt % 24);
    int n = (cnt >= 24 && start < cnt) ? (int)((cnt - start) / 24) : 0;
    for (int i = 0; i < n && got < 8; i++, got++) {
        fcGetLed(s_bits[p], start, i, raw[got]);
    }
    portEXIT_CRITICAL(&s_capMux);
    int pos = 0;
    for (int i = 0; i < got && pos < buflen - 10; i++) {
        pos += snprintf(buf + pos, (size_t)(buflen - pos), "%02X%02X%02X ",
                        raw[i][m[0]], raw[i][m[1]], raw[i][m[2]]);
    }
    if (pos > 0 && buf[pos - 1] == ' ') buf[pos - 1] = '\0';
    if (pos == 0) snprintf(buf, (size_t)buflen, "-");
}

// ---------- v32.43 诊断②：本帧高位直方图（16 段 × 100ns）+ 判 0/判 1 均值 ----------
// 读法：前几段是 0 码簇、后几段是 1 码簇；两簇之间是空的 → 有救，调阈值就行；
// 中间每一段都有几千位 → 两簇已经糊在一起，任何阈值都会误判，只能改硬件。
void fcRxHistStr(char* buf, int buflen) {
    if (buf == NULL || buflen < 8) return;
    if (g_rxFrameEnd == 0) { snprintf(buf, (size_t)buflen, "-"); return; }
    int pos = 0;
    for (int b = 0; b < 16 && pos < buflen - 8; b++) {
        uint32_t sum = (uint32_t)s_hist[b * 2] + s_hist[b * 2 + 1];
        pos += snprintf(buf + pos, (size_t)(buflen - pos), "%u,", (unsigned)sum);
    }
    if (pos > 0) buf[pos - 1] = '\0';
}

// ---------- v32.39e 诊断③：跨帧累计直方图（≈两次读取之间的全部帧），读后清零 ----------
// 与「本帧直方图」对照：本帧没有 1 码而累计有 → 帧在黑/数据之间交替（跳变根源）；
// 累计也没有 → 飞控线上从头到尾就没发过像样的 1 码（BF/飞控侧问题）。
void fcRxHistWinStr(char* buf, int buflen) {
    if (buf == NULL || buflen < 8) return;
    uint32_t snap[FC_HIST_BINS];
    portENTER_CRITICAL(&s_capMux);
    memcpy(snap, s_histWin, sizeof(snap));
    memset(s_histWin, 0, sizeof(s_histWin));
    portEXIT_CRITICAL(&s_capMux);
    int pos = 0;
    for (int b = 0; b < 16 && pos < buflen - 8; b++) {
        uint32_t sum = snap[b * 2] + snap[b * 2 + 1];
        pos += snprintf(buf + pos, (size_t)(buflen - pos), "%u,", (unsigned)sum);
    }
    if (pos > 0) buf[pos - 1] = '\0';
}

// ---------- v32.39e 诊断④：本帧前 96 位的原始位宽，RLE 压缩（50ns 单位）----------
// 纯红正常波形（900ns 周期）应为 `5×16 11×8` 循环 —— 5≈250ns(0码) / 11≈550ns(1码)。
// 全是 5 = 线上没有 1 码；11 的段变长/变碎 = 信号质量问题；无 24 周期结构 = 对齐乱。
void fcRxWidthRle(char* buf, int buflen) {
    if (buf == NULL || buflen < 8) return;
    uint16_t w[96];
    uint16_t n;
    portENTER_CRITICAL(&s_capMux);
    n = s_dbgN;
    if (n > 96) n = 96;
    memcpy(w, s_dbgW, (size_t)n * sizeof(uint16_t));
    portEXIT_CRITICAL(&s_capMux);
    int pos = 0;
    for (int i = 0; i < n && pos < buflen - 12; ) {
        int j = i + 1;
        while (j < n && w[j] == w[i]) j++;
        // 50ns 单位：8 cycle = 50ns（160MHz）
        pos += snprintf(buf + pos, (size_t)(buflen - pos), "%ux%d ",
                        (unsigned)((w[i] + 4u) >> 3), j - i);
        i = j;
    }
    if (pos > 0) buf[pos - 1] = '\0';
    else snprintf(buf, (size_t)buflen, "-");
}

// ---------- v32.39e 诊断⑤：按每帧 1 码数分桶（黑 <32 · 中间 32~200 · 数据 >200），读后清零 ----------
void fcRxFbStr(char* buf, int buflen) {
    if (buf == NULL || buflen < 8) return;
    uint32_t b0, b1, b2;
    portENTER_CRITICAL(&s_capMux);
    b0 = g_rxFb[0]; b1 = g_rxFb[1]; b2 = g_rxFb[2];
    g_rxFb[0] = g_rxFb[1] = g_rxFb[2] = 0;
    portEXIT_CRITICAL(&s_capMux);
    snprintf(buf, (size_t)buflen, "%u/%u/%u", (unsigned)b0, (unsigned)b1, (unsigned)b2);
}
