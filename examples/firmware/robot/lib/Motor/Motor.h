// 4 輪のオムニホイール。車輪 i は正面から時計回りに 45 + 90 * i 度の位置にあり、
// 向きのピン（HIGH = 正転）と速さのピン（PWM 0〜255）の 2 本で回す
#pragma once
#include <Arduino.h>

class Motor {
public:
    void begin();
    // angle: 進む向き（正面 0、時計回りがプラス）、speed: 0〜255、turn: 旋回（プラスで時計回り）
    void drive(float angle, float speed, float turn);
    void stop();

private:
    const int dirPin_[4] = {2, 4, 6, 8};
    const int pwmPin_[4] = {3, 5, 7, 9};
    const float wheelDeg_[4] = {45, 135, 225, 315};
};
