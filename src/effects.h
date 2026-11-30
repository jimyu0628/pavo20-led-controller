#pragma once
// ============================================================
// 灯效引擎：RGB 结构 + HSV 转换 + 9 种灯效渲染
// ============================================================

#include <stdint.h>
#include "config.h"

// ---------- 颜色结构 ----------
struct RGB {
    uint8_t r, g, b;
    RGB() : r(0), g(0), b(0) {}
    RGB(uint8_t _r, uint8_t _g, uint8_t _b) : r(_r), g(_g), b(_b) {}
    RGB& operator*=(float f) { r = (uint8_t)(r * f); g = (uint8_t)(g * f); b = (uint8_t)(b * f); return *this; }
};

// 8 色（说明书顺序：白红黄蓝绿青品红、关闭）
extern const RGB COLORS[COLOR_COUNT];

// 亮度档 100/75/50/25%
extern const uint8_t BRIGHT_SCALE[BRIGHT_COUNT];

// HSV → RGB（h: 0~359, s/v: 0~255）
void hsv2rgb(uint16_t h, uint8_t s, uint8_t v, RGB& out);

// 渲染灯效到 out（mode: 1~9，phase 为归一化相位 0~999，一个循环 = 一个动画周期）
// 1.1.02：公式逐条对齐网页预览 px()，phase 由主循环按真实时间推进（不再每帧 +1）。
// 1.1.07：新增 periodMs —— 模式 6「爆闪」闪光时长固定，只有停顿随档位变，
//         需要绝对周期把相位换算成毫秒；其他模式忽略此参数。
void renderEffect(RGB* out, int n, int mode, const RGB& color, int phase,
                  uint32_t periodMs);

// 给整条灯带应用亮度系数
void applyBrightness(RGB* leds, int n, uint8_t scale);
