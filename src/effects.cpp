#include "effects.h"
#include <math.h>

const RGB COLORS[COLOR_COUNT] = {
    {255, 255, 255}, // 0 白
    {255,   0,   0}, // 1 红
    {255, 255,   0}, // 2 黄
    {  0,   0, 255}, // 3 蓝
    {  0, 255,   0}, // 4 绿
    {  0, 255, 255}, // 5 青
    {255,   0, 255}, // 6 品红
    {  0,   0,   0}, // 7 关闭
};

const uint8_t BRIGHT_SCALE[BRIGHT_COUNT] = {255, 191, 128, 64}; // 100/75/50/25%

// ---------- HSV → RGB ----------
void hsv2rgb(uint16_t h, uint8_t s, uint8_t v, RGB& out) {
    h %= 360;
    uint8_t region = (uint8_t)(h / 60);
    uint8_t f = (uint8_t)(h % 60);
    uint8_t p = (uint8_t)(v * (255 - s) / 255);
    uint8_t q = (uint8_t)(v * (255 - s * f / 60) / 255);
    uint8_t t = (uint8_t)(v * (255 - s * (60 - f) / 60) / 255);
    switch (region) {
        case 0: out = {v, t, p}; break;
        case 1: out = {q, v, p}; break;
        case 2: out = {p, v, t}; break;
        case 3: out = {p, q, v}; break;
        case 4: out = {t, p, v}; break;
        default: out = {v, p, q}; break;
    }
}

// ---------- 亮度 ----------
void applyBrightness(RGB* leds, int n, uint8_t scale) {
    for (int i = 0; i < n; i++) {
        leds[i].r = (uint8_t)(leds[i].r * scale / 255);
        leds[i].g = (uint8_t)(leds[i].g * scale / 255);
        leds[i].b = (uint8_t)(leds[i].b * scale / 255);
    }
}

// ---------- 工具 ----------
static RGB scaled(const RGB& c, float f) {
    RGB r = c;
    r *= f;
    return r;
}

// ============================================================
// 1.1.02：九种效果整体按网页预览 px()（web_page.h）的公式重写。
//
// 旧版两套时间模型各算各的：网页是「固定周期 per = max(300, 2400-speed*21)
// 毫秒跑完一圈」，固件却是「每帧 phase++，各效果自己定义一圈要多少帧」
// （呼吸 100 帧、彩虹流动 180 帧……），结果同样是速度 55，网页 1.245s
// 一圈、灯带呼吸要 10.1s、彩虹要 18s —— 用户看到的就是「web 正常、灯带过慢」。
//
// 现在统一为归一化相位 ph = phase/1000 ∈ [0,1)：一个 ph 循环 =
// 一个完整动画周期 = fxPeriodMs()，与网页 per 完全同式。形态也照抄 px()，
// 这样预览和实物是同一套动画。
// ============================================================
#define TAU 6.2831853f

static inline float phOf(int phase) { return (float)phase / 1000.0f; }
static inline float denom(int n)    { return (n > 1) ? (float)(n - 1) : 1.0f; }

// 1.3.09：取所选颜色的色相，作为彩虹类灯效（7~9）的灯带起始色。
// 白 / 黑没有色相（s=0），回落到 0°（红），与旧版起点一致。
static uint16_t hueOf(const RGB& c) {
    float r = (float)c.r / 255.0f, g = (float)c.g / 255.0f, b = (float)c.b / 255.0f;
    float mx = fmaxf(r, fmaxf(g, b)), mn = fminf(r, fminf(g, b));
    float d = mx - mn;
    if (d < 1e-6f) return 0;
    float h;
    if (mx == r)      h = ((g - b) / d + (g < b ? 6.0f : 0.0f)) * 60.0f;
    else if (mx == g) h = ((b - r) / d + 2.0f) * 60.0f;
    else              h = ((r - g) / d + 4.0f) * 60.0f;
    return (uint16_t)h % 360;
}

// mode 1: 单色常亮
static void fxSolid(RGB* out, int n, const RGB& c, float ph) {
    for (int i = 0; i < n; i++) out[i] = c;
}

// mode 2: 单色呼吸 —— 网页 v = 0.06+0.94*(0.5+0.5*sin(ph*2pi - pi/2))
static void fxBreath(RGB* out, int n, const RGB& c, float ph) {
    float v = 0.06f + 0.94f * (0.5f + 0.5f * sinf(ph * TAU - 1.5708f));
    for (int i = 0; i < n; i++) out[i] = scaled(c, v);
}

// mode 3: 单跑马灯光斑 —— 网页 exp(-dd*dd*0.225)，dd 取环绕最短距离
//   1.3.09：系数 0.9→0.225（/4），光斑宽度 ×2，亮灯部分加长一倍、顿挫感更少
static void fxMarquee(RGB* out, int n, const RGB& c, float ph) {
    float p = ph * (float)n;
    for (int i = 0; i < n; i++) {
        float dd = fabsf((float)i - p);
        float wrap = (float)n - dd;
        if (wrap < dd) dd = wrap;
        out[i] = scaled(c, expf(-dd * dd * 0.225f));
    }
}

// mode 4: 双边跑马灯（一对光斑反向绕行，宽度同步 ×2）
static void fxMarquee2(RGB* out, int n, const RGB& c, float ph) {
    float p1 = ph * (float)n;
    float p2 = (1.0f - ph) * (float)n;
    for (int i = 0; i < n; i++) {
        float a1 = fabsf((float)i - p1);
        float a2 = fabsf((float)i - p2);
        float v = fmaxf(expf(-a1 * a1 * 0.225f), expf(-a2 * a2 * 0.225f));
        out[i] = scaled(c, v);
    }
}

// mode 5: 导向 —— 光点带平方衰减尾巴（长度 45% 灯带）
static void fxGuide(RGB* out, int n, const RGB& c, float ph) {
    float p = ph * (float)n;
    float tail = (float)n * 0.45f;
    for (int i = 0; i < n; i++) {
        float dd = fmodf((float)i - p + (float)n, (float)n);
        float v = (dd < tail) ? (1.0f - dd / tail) * (1.0f - dd / tail) : 0.0f;
        out[i] = scaled(c, v);
    }
}

// mode 6: 爆闪 —— 整条同步「闪两下 + 长停顿」循环。
//   1.1.07：档位改叫「间隔」，只控制两轮之间的长停顿；闪光两下的时长固定：
//     0~124ms 亮、124~207ms 灭、207~332ms 亮、332ms~周期末 长停顿。
//   65 档时长停顿 = 704ms（总周期 1036ms），与改版前完全一致。
//   用绝对毫秒而非相位比例，才不会「调间隔把闪光也拉长/缩短」。
//   与网页 px() 的 case 6 逐字对应，别只改一处。
static void fxDoubleFlash(RGB* out, int n, const RGB& c, float ph,
                          uint32_t periodMs) {
    float ms = ph * (float)periodMs;
    bool on = (ms < 124.0f) || (ms >= 207.0f && ms < 332.0f);
    for (int i = 0; i < n; i++) out[i] = on ? c : RGB();
}

// mode 7: 彩虹呼吸 —— 沿灯带两圈彩虹 + 整体呼吸（网页 h=h0+i/d*720）
//   1.1.05：原来一条彩虹铺满整条灯带，16 颗时每颗色差很小、看着不明显，
//   改成两圈，同样长度下色相对比翻倍。
//   1.3.09：加 h0 = 所选颜色的色相，作为灯带起始颜色。
static void fxRainbowBreath(RGB* out, int n, const RGB& c, float ph) {
    uint16_t h0 = hueOf(c);
    float v = 0.08f + 0.92f * (0.5f + 0.5f * sinf(ph * TAU));
    float d = denom(n);
    for (int i = 0; i < n; i++) {
        uint16_t h = (uint16_t)((float)h0 + (float)i / d * 720.0f) % 360;
        hsv2rgb(h, 255, (uint8_t)(255.0f * v), out[i]);
    }
}

// mode 8: 彩虹流动 —— h=(h0+i/d*720 + ph*360)%360（空间两圈，时间仍一圈）
static void fxRainbowFlow(RGB* out, int n, const RGB& c, float ph) {
    uint16_t h0 = hueOf(c);
    float d = denom(n);
    for (int i = 0; i < n; i++) {
        uint16_t h = (uint16_t)((float)h0 + (float)i / d * 720.0f + ph * 360.0f) % 360;
        hsv2rgb(h, 255, 255, out[i]);
    }
}

// mode 9: 双边彩虹 —— h=(h0+|2*i/d-1|*360)%360，网页里是静止图案（无 ph 项）
static void fxRainbow2(RGB* out, int n, const RGB& c, float ph) {
    uint16_t h0 = hueOf(c);
    float d = denom(n);
    for (int i = 0; i < n; i++) {
        uint16_t h = (uint16_t)((float)h0 + fabsf(2.0f * (float)i / d - 1.0f) * 360.0f) % 360;
        hsv2rgb(h, 255, 255, out[i]);
    }
}

// ---------- 总入口 ----------
void renderEffect(RGB* out, int n, int mode, const RGB& color, int phase,
                  uint32_t periodMs) {
    // 颜色纯黑（自选色默认 = 旧「关」语义）时彩虹也全灭；彩虹起始色相由 hueOf(color) 取
    if (mode >= 7 && color.r == 0 && color.g == 0 && color.b == 0) {
        for (int i = 0; i < n; i++) out[i] = RGB();
        return;
    }
    float ph = phOf(phase);
    switch (mode) {
        case 1: fxSolid(out, n, color, ph); break;
        case 2: fxBreath(out, n, color, ph); break;
        case 3: fxMarquee(out, n, color, ph); break;
        case 4: fxMarquee2(out, n, color, ph); break;
        case 5: fxGuide(out, n, color, ph); break;
        case 6: fxDoubleFlash(out, n, color, ph, periodMs); break;
        case 7: fxRainbowBreath(out, n, color, ph); break;
        case 8: fxRainbowFlow(out, n, color, ph); break;
        case 9: fxRainbow2(out, n, color, ph); break;
        default: for (int i = 0; i < n; i++) out[i] = RGB(); break;
    }
}
