// SPI の代役。送ったものは捨て、読むと 0 になる
#pragma once
#include <Arduino.h>

#define SPI_MODE0 0x00
#define SPI_MODE1 0x04
#define SPI_MODE2 0x08
#define SPI_MODE3 0x0C

struct SPISettings {
    SPISettings(uint32_t = 4000000, int = MSBFIRST, int = SPI_MODE0) {}
};

class SPIClass {
public:
    void begin() {}
    void end() {}
    void setMOSI(int) {}
    void setMISO(int) {}
    void setSCK(int) {}
    void setCS(int) {}
    void beginTransaction(const SPISettings&) {}
    void endTransaction() {}
    uint8_t transfer(uint8_t) { return 0; }
    uint16_t transfer16(uint16_t) { return 0; }
    void transfer(void* buf, size_t n) { std::memset(buf, 0, n); }
};
extern SPIClass SPI, SPI1, SPI2;
