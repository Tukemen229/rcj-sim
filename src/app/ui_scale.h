// 画面の大きさの倍率を、窓の大きさに対する割合で決める
#pragma once
#include <algorithm>
#include <cmath>

namespace rcj {

constexpr float kUiRefW = 1280, kUiRefH = 820;  // 倍率 100% の基準の窓の大きさ
constexpr float kUiMin = 0.75f;                 // これより小さくはしない

// 窓（幅 w・高さ h）が基準の何倍か。幅と高さの小さいほうに合わせ、5% きざみにする
inline float ratioUiScale(float w, float h) {
    const float s = std::min(w / kUiRefW, h / kUiRefH);
    return std::max(kUiMin, std::round(s * 20) / 20);
}

}  // namespace rcj
