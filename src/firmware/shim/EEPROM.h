// EEPROM（電源を切っても残るメモリ）の代役。シミュレーターでは残らず、ロボットを作り直すたびに新品（全部 255）に戻る
#pragma once
#include <Arduino.h>

class EEPROMClass {
public:
    EEPROMClass() { std::memset(data_, 0xFF, sizeof data_); }
    int length() const { return kSize; }
    uint8_t read(int i) const { return inside(i, 1) ? data_[i] : 0xFF; }
    void write(int i, uint8_t v) { if (inside(i, 1)) data_[i] = v; }
    void update(int i, uint8_t v) { write(i, v); }
    template <class T> T& get(int i, T& v) const {
        if (inside(i, sizeof v)) std::memcpy(&v, data_ + i, sizeof v);
        return v;
    }
    template <class T> const T& put(int i, const T& v) {
        if (inside(i, sizeof v)) std::memcpy(data_ + i, &v, sizeof v);
        return v;
    }

private:
    static const int kSize = 4284;  // Teensy 4.1 と同じ
    static bool inside(int i, size_t n) { return i >= 0 && (size_t)i + n <= (size_t)kSize; }
    uint8_t data_[kSize];
};
extern EEPROMClass EEPROM;
