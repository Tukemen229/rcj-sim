// 再生の速さの選び方（画面のスライダーと矢印キー）。0.25 刻みで 0.25〜8 倍
#pragma once

#include <algorithm>
#include <cmath>

namespace rcj {

constexpr double kPlaySpeedStep = 0.25;
constexpr double kPlaySpeedMin = 0.25;
constexpr double kPlaySpeedMax = 8.0;

// スライダー用: 0.25 刻みにそろえ、0.25〜8 倍に収める
inline double snapPlaySpeed(double v) {
    return std::clamp(std::round(v / kPlaySpeedStep) * kPlaySpeedStep, kPlaySpeedMin, kPlaySpeedMax);
}

// 矢印キー: dir（+1 速く / -1 遅く）へ 0.25 進めた速さ。刻みに無い値からは、その向きの次の刻みへ。端ではそのまま
inline double stepPlaySpeed(double current, int dir) {
    const double eps = 1e-9;
    const double k = dir > 0 ? std::floor(current / kPlaySpeedStep + eps) + 1 : std::ceil(current / kPlaySpeedStep - eps) - 1;
    return std::clamp(k * kPlaySpeedStep, kPlaySpeedMin, kPlaySpeedMax);
}

// スライダーのつまみの位置（0〜1）
inline double playSpeedFraction(double v) {
    return (std::clamp(v, kPlaySpeedMin, kPlaySpeedMax) - kPlaySpeedMin) / (kPlaySpeedMax - kPlaySpeedMin);
}

// コマ送りモードで → キーを押したときに進める時間 [s]。モードでなければ 0。Shift を押しながらなら 10 コマ
constexpr double kFrameStep = 0.02;
inline double frameStepAdvance(bool stepMode, bool rightPressed, bool shift) {
    if (!stepMode || !rightPressed) return 0;
    return shift ? 10 * kFrameStep : kFrameStep;
}

}  // namespace rcj
