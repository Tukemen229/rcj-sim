// 割り込みタイマーの代役（何もしない）。ドリブラーの ESC へのパルス出力に使われているだけなので、
// シミュレーターはパルス幅の設定値（ESCControl::getPulseUs）を直接読む。
#pragma once
#include <Arduino.h>

class IntervalTimer {
public:
    bool begin(void (*)(), uint32_t) { return true; }
    void end() {}
};
