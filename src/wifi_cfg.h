#pragma once
// ============================================================
// WiFi 热点 + Web 设置（ESP32-C3 AP 模式）
//   - 热点名 PavoLED-XX（与 BLE 广播名同源，device_name.h）/ 密码 12345678（WPA2）
//   - 上电开启；captive portal（DNS 劫持 + 302）让手机自动弹控制页
//   - v32.21 关闭策略：没有设备连热点、没有 HTTP 请求、没有蓝牙连接，
//     三者同时安静满 60 秒 → 关 WiFi + 蓝牙，只留灯带（需断电重启才恢复）
//     网页上不再提供「关闭 WiFi」按钮，全部交给闲置判定
//   - Web 设置：模式/颜色/速度/亮度/灯带长度（复用按键同一套状态）
// ============================================================
#include <stdint.h>

// 初始化 AP + HTTP 服务器（setup 中调用一次，需在 nvsInit 之后）
void wifiCfgInit();

// 主循环每秒调用：执行闲置关闭判定（到点在 pwrTask 里真正动手）
void wifiCfgPoll(uint32_t nowMs);

// 热点状态：0=已关闭 1=开启(未连过) 2=开启(曾连/保持期)
int wifiCfgState();

// 热点诊断字符串（SSID/IP），供心跳显示；热点关闭时返回 ""
const char* wifiCfgStr();

// 开机信息（版本/灯数/模式等），串口错过启动日志时 Web 调试区可看
void wifiCfgSetBootInfo(const char* s);
// v32.14：热点诊断串（在线设备数 + 距自动关闭剩余秒数，off<0 表示有人在线不会关）
const char* wifiCfgDiag();
const char* wifiCfgBootInfo();

// v32.21：距自动关闭还剩几秒（网页「连接」页倒计时）；-1 = 有人在用、不会关
int wifiCfgIdleLeft();

// DNS 劫持（captive portal）是否绑定成功：1=ok 0=fail/未启动
int wifiCfgDnsOk();

// ---- Web 设置接口（由 main.cpp 实现，读写主程序状态） ----
int  webGetMode();
int  webGetColor();
int  webGetSpeed();   // v32.21：1~100（原来是 0/1/2 档位）
int  webGetBright();  // v32.21：0~100（原来是 0~3 档位）
int  webGetCalib();
bool webIsCalibrating();
// v32.30：飞控侧应该发多少颗（本板颗数 ÷ 比例，向上取整）。网页日志里与
// 「末帧 N 颗」并排显示 —— 那个数字是**本板解出的位数 ÷ 24**，不是飞控配置，
// 两者对不上就说明飞控侧灯数设错了，或者本帧有位被多算/少算。
int  webGetRatio();
int  webGetFcNeed();
void webSetMode(int v);
void webSetColor(int v);
void webSetSpeed(int v);
void webSetBright(int v);
void webSetCount(int v); // 设置 LED 数量（1~128，断电记忆，等价按键标定）
int  webGetFcOrder();    // v32.23：飞控 LED 字节顺序索引 0~5（0=GRB…5=BGR）
void webSetFcOrder(int v); // v32.23：改飞控字节顺序（颜色不对时逐个试），断电记忆
int  webGetBleAdv();     // v32.32：BLE 广播开关 0/1（默认 0=关，减少对灯带的干扰）
void webSetBleAdv(int v); // v32.32：开关手机蓝牙调参广播，即时生效，断电记忆
int  webGetCapDrop();    // v32.32：采集窗超时关闭次数（涨=收不到飞控帧）
// v32.36：灯效模式（1~9）与飞控「开关」的关系
//   fcctl=1（默认）灯效模式每 400ms 嗅探一帧，全黑帧=飞控要求关灯 → 本板跟着灭；
//   嗅不到帧（超 2 秒）= 没飞控 → 常亮。fcctl=0 完全不理会飞控。
int  webGetFcCtl();      // 是否启用接管 0/1
int  webGetFcLed();      // 飞控当前要求：1=亮 0=灭
int  webGetFcLive();     // 1=最近有从飞控读到状态（有信号）0=没信号（此时常亮）
void webSetFcCtl(int v); // 开/关接管，即时生效，断电记忆
// v32.37：单颗跳变抑制 —— 纯色时「个别灯随机亮/灭」的输出端兜底。
//   diff=本帧与上一帧不同的颗数，isol=被判成孤立跳变而沿用上一帧的颗数。
//   纯红静止时两个数都应接近 0；长期非 0 且大幅波动 = 解出来的帧本身在变。
int  webGetGlitchFix();
int  webGetOutDiff();
int  webGetOutIsol();
void webSetGlitchFix(int v);
// v32.38：把「变化」拆成三档 + 位差 + 冻结画面自检
//   OutDiff=大幅变化(≥72)颗数（纯色静止时必须 0）· OutMicro=微差(1~71)颗数
//   OutMax=本帧最大通道差（静止时应 ≤2）· RxBitDiff=与上一帧不同的位数（必须是 0）
//   Test=1 表示正在「冻结画面原样重发」，用来把「解码」和「输出」一刀切开
int  webGetOutMicro();
int  webGetOutMax();
int  webGetRxBitDiff();
int  webGetTest();
void webSetTest(int on);
// v32.39：瞬时值会被「刚好正常」的一次采样骗过去（v32.38 现场看到 0、灯却在跳），
//   所以补两个 5 秒窗口统计：
//     RxBitDiffMax = 窗口内最大位差（0 = 这 5 秒一帧都没判反）
//     RxBitDiffN   = 窗口内位差 ≠ 0 的帧数
//   另外给「输出侧」一个自证：TxSum=交给 DMA 的字节流校验和，TxSumChg=与上一帧
//   不同的次数（画面静止时必须恒 0）。两者都 0 而灯还在变 → 只可能是灯珠侧硬件。
int  webGetRxBitDiffMax();
int  webGetRxBitDiffN();
// v32.40：判决质量四件套（治「随机 1/3 颗稍暗」的那组数）
//   RxBitDiffRaw = 沿用上一帧**之前**的原始位差 —— 说明判得有多烂
//   RxAmbig      = 本帧落在临界带（离阈值 ±31ns）的位数
//   RxHeld       = 其中被改用「上一帧的位」的位数（这些位原本会随机翻 → 灯忽明忽暗）
//   RxSep        = 本帧 0/1 两簇之间空隙的宽度（ns）；Cluster=1 分得开、0 重叠
int  webGetRxBitDiffRaw();
int  webGetRxAmbig();
int  webGetRxHeld();
int  webGetRxSep();
int  webGetRxCluster();
// 本 5 秒窗口里真正解出过多少帧。为 0 时上面所有「位差/变化」都是旧值，不能当判据。
int  webGetBdWindowFrames();
// v32.41：1=阈值校准生效；0=阈值不可信已自动降级为「占空比判据」（thr 值此时不作数）
int  webGetRxCal();
// v32.42：判 0 / 判 1 的位的高电平均值，以及 k-means 两簇中心（ns）。
//   判0高 ≈ 判1高 = 整帧被判成一类（现场「BF 发色却全黑」就是这个形态）。
int  webGetRxH0();
int  webGetRxH1();
int  webGetRxC0();
int  webGetRxC1();
unsigned webGetTxSum();
int  webGetTxSumChg();
int  webGetTxRepeat();   // 每帧连发几遍（v32.39 默认 2）
int  webGetTxResetUs();  // 帧内复位低电平（µs，v32.39 ≈ 333）
// v32.39：灰阶自检 —— 发一条已知的亮度阶梯，专门验「输出通路」。
//   冻结自检看不出「锁存不全」（静止画面下上一帧和本帧一样，错也错成一样）。
int  webGetRamp();
void webSetRamp(int on);
// v32.33：上次重启前执行到哪一步（崩溃落点）· 崩之前跑了多少秒
//   靠 RTC 内存跨重启保存，专治「死机了但看不到任何现场」——
//   配「复位原因」一起看：PANIC/看门狗 + 落点，就能缩到具体哪个函数。
int  webGetLastStage();
int  webGetLastUp();
const char* webStageName(int st);
// v32.29：运行健康诊断（网页日志显示，专治「灯全灭、日志也不动」这类现场问题）
int  webGetTxRate();     // 每秒真正推给灯带的帧数（0 = 主循环没跑或 RMT 废了）
int  webGetTxFail();     // RMT 发送失败累计（涨过 = 输出被打断过）
int  webGetLoopGap();    // 最近一秒主循环最长间隔（ms，正常约 10）
int  webGetFcSilent();   // 距上一帧飞控信号的秒数
int  webGetRxReset();    // 采集链路自愈次数
// 立即按当前设置刷新灯带（模式切换即时生效）
void webApplyNow();
