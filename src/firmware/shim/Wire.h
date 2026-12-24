// I2C の代役。送ったものは捨て、読むと「何も届いていない」になる。
// I2C の部品（BNO055 以外）の値を使いたいときは、その部品のライブラリの代わりの .h を自分で書く（docs/firmware-bridge.md の INCLUDE）
#pragma once
#include <Arduino.h>

class TwoWire {
public:
    void setSDA(int) {}
    void setSCL(int) {}
    void begin(int = 0) {}
    void end() {}
    void setClock(uint32_t) {}
    void beginTransmission(int) {}
    int endTransmission(bool = true) { return 0; }  // 0 = うまくいった（つながるまで待つプログラムが止まらないように）
    size_t write(int) { return 1; }
    size_t write(const uint8_t*, size_t n) { return n; }
    int requestFrom(int, int, bool = true) { return 0; }
    int available() { return 0; }
    int read() { return -1; }
    int peek() { return -1; }
};
extern TwoWire Wire, Wire1, Wire2;
