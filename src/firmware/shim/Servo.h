// Servo ライブラリの代役。ドリブラーの ESC（ブラシレスモーターの速さを決める部品）によく使われる。
// 書いたパルス幅 [µs] をピンごとに覚えておき、つなぎ役が rcj_fw::servoUs(pin) で読む（実際には何も動かさない）
#pragma once
#include <Arduino.h>

#include "shim_state.h"

class Servo {
public:
    uint8_t attach(int pin, int minUs = 544, int maxUs = 2400) {
        if (pin < 0 || pin >= 64) return 0;
        pin_ = pin;
        min_ = minUs;
        max_ = maxUs;
        return 1;
    }
    void detach() {
        if (pin_ >= 0) shim::servo_us[pin_] = 0;
        pin_ = -1;
    }
    // 角度（0〜180）。544 以上の値は、パルス幅 [µs] として扱う（本物の Servo と同じ）
    void write(int value) {
        if (value < 544) value = min_ + (max_ - min_) * std::clamp(value, 0, 180) / 180;
        writeMicroseconds(value);
    }
    void writeMicroseconds(int us) {
        us_ = std::clamp(us, min_, max_);
        if (pin_ >= 0) shim::servo_us[pin_] = us_;
    }
    int read() const { return (us_ - min_) * 180 / (max_ - min_); }
    int readMicroseconds() const { return us_; }
    bool attached() const { return pin_ >= 0; }

private:
    int pin_ = -1, min_ = 544, max_ = 2400, us_ = 1500;
};
