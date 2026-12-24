// 頭脳どうしで共通に使う、動かし方の小道具
#pragma once
#include <algorithm>
#include <cmath>

#include "sim/controller.h"
#include "sim/vec2.h"

namespace rcj {

// 「go_angle の方向へ speed で進み、turn だけ旋回する」をモーターの値に直す（車輪の位置は s から）。
// AIR 実機の MOTOR::calc と同じ式（sin(進む角度 - 車輪の角度) * 速さ + 旋回）。
inline Command omniDrive(const SensorData& s, double go_angle_deg, double speed, double turn) {
    Command c;
    for (int i = 0; i < s.wheel_count; i++) {
        c.motor[i] = std::sin(deg2rad(go_angle_deg - s.wheel_angle_deg[i])) * speed + turn;
    }
    return c;
}

// 既定の形（4 輪が 45, 135, 225, 315 度）のとき
inline Command omniDrive(double go_angle_deg, double speed, double turn) { return omniDrive(SensorData(), go_angle_deg, speed, turn); }

// コンパスを見て target_deg の向きを保つための旋回量（比例制御）
inline double headingHold(const SensorData& s, double target_deg = 0, double kp = 1.5, double limit = 60) {
    return std::clamp(kp * wrap180(target_deg - s.heading_deg), -limit, limit);
}

}  // namespace rcj
