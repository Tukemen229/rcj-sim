// 自動で進むタイマー（elapsedMillis / elapsedMicros）の代役。シミュレーターの時刻で進む
#pragma once
#include <Arduino.h>

template <uint32_t (*Now)()> class RcjElapsed {
public:
    RcjElapsed(unsigned long v = 0) : start_(Now() - (uint32_t)v) {}
    operator unsigned long() const { return (uint32_t)(Now() - start_); }
    RcjElapsed& operator+=(unsigned long v) { start_ -= (uint32_t)v; return *this; }
    RcjElapsed& operator-=(unsigned long v) { start_ += (uint32_t)v; return *this; }

private:
    uint32_t start_;
};
typedef RcjElapsed<millis> elapsedMillis;
typedef RcjElapsed<micros> elapsedMicros;
