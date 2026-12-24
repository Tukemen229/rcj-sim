#include <Adafruit_BNO055.h>
#include <Arduino.h>
#include <EEPROM.h>
#include <SPI.h>
#include <Wire.h>

#include "shim_state.h"

namespace shim {
double now_ms = 0;
double heading_deg = 0;
int analog_in[64] = {0};
int pwm_out[64] = {0};
int digital[64] = {0};
int servo_us[64] = {0};
int (*analog_hook)(int pin) = nullptr;
}  // namespace shim

HardwareSerial Serial, Serial1, Serial2, Serial3, Serial4, Serial5, Serial6, Serial7, Serial8;
TwoWire Wire, Wire1, Wire2;
SPIClass SPI, SPI1, SPI2;
EEPROMClass EEPROM;
CrashReportClass CrashReport;
uint32_t shim_SRC_SRSR = 1;

static bool validPin(int pin) { return pin >= 0 && pin < 64; }

// 割り込み
static void (*isr[64])() = {nullptr};
static int isrMode[64] = {0};
static bool driven[64] = {false};  // つなぎ役（基板の側）が値を決めたピン
void attachInterrupt(int pin, void (*fn)(), int mode) {
    if (!validPin(pin)) return;
    isr[pin] = fn;
    isrMode[pin] = mode;
}
void detachInterrupt(int pin) { if (validPin(pin)) isr[pin] = nullptr; }
void shim::setInput(int pin, int value) {
    if (!validPin(pin)) return;
    const bool before = digital[pin] != 0, after = value != 0;
    digital[pin] = value;
    driven[pin] = true;
    if (before == after || !isr[pin]) return;
    if (isrMode[pin] == CHANGE || isrMode[pin] == (after ? RISING : FALLING)) isr[pin]();
}

uint32_t millis() { return (uint32_t)shim::now_ms; }
uint32_t micros() { return (uint32_t)(shim::now_ms * 1000.0); }
void delay(uint32_t) {}
void delayMicroseconds(uint32_t) {}
// 何もつながっていない INPUT_PULLUP のピンは HIGH（スイッチは押されていない）
void pinMode(int pin, int mode) {
    if (validPin(pin) && mode == INPUT_PULLUP && !driven[pin]) shim::digital[pin] = HIGH;
}
void digitalWrite(int pin, int value) { if (validPin(pin)) shim::digital[pin] = value; }
int digitalRead(int pin) { return validPin(pin) ? shim::digital[pin] : 0; }
int analogRead(int pin) {
    if (shim::analog_hook) {
        int v = shim::analog_hook(pin);
        if (v >= 0) return v;
    }
    return validPin(pin) ? shim::analog_in[pin] : 0;
}
void analogWrite(int pin, int value) { if (validPin(pin)) shim::pwm_out[pin] = value; }
void analogWriteFrequency(int, float) {}
void digitalToggle(int pin) { digitalWrite(pin, digitalRead(pin) ? LOW : HIGH); }

// 乱数（xorshift）。0 が種だと 0 しか出ないので、本物と同じく 0 は無視する
static uint32_t rng = 1;
void randomSeed(uint32_t seed) { if (seed) rng = seed; }
static uint32_t nextRandom() {
    rng ^= rng << 13;
    rng ^= rng >> 17;
    rng ^= rng << 5;
    return rng;
}
long random(long max) { return max > 0 ? (long)(nextRandom() % (uint32_t)max) : 0; }
long random(long min, long max) { return min < max ? min + random(max - min) : min; }

// Teensy のコアと同じく、serialEvent は実機のプログラムが書いていなければ何もしない（weak = 書いてあればそちらを使う）。
// Visual Studio には weak が無いので、「無ければこちらを使う」というリンカーの指定（alternatename）で同じことをする
#if defined(_MSC_VER)
#define RCJ_SERIAL_EVENT(n)                                  \
    extern "C" void rcj_default_serialEvent##n() {}          \
    __pragma(comment(linker, "/alternatename:?serialEvent" #n "@@YAXXZ=rcj_default_serialEvent" #n))
#else
#define RCJ_SERIAL_EVENT(n) \
    __attribute__((weak)) void serialEvent##n() {}
#endif
RCJ_SERIAL_EVENT()
RCJ_SERIAL_EVENT(1)
RCJ_SERIAL_EVENT(2)
RCJ_SERIAL_EVENT(3)
RCJ_SERIAL_EVENT(4)
RCJ_SERIAL_EVENT(5)
RCJ_SERIAL_EVENT(6)
RCJ_SERIAL_EVENT(7)
RCJ_SERIAL_EVENT(8)

namespace rcj_fw {
void runSerialEvents() {
    if (Serial.available()) serialEvent();
    if (Serial1.available()) serialEvent1();
    if (Serial2.available()) serialEvent2();
    if (Serial3.available()) serialEvent3();
    if (Serial4.available()) serialEvent4();
    if (Serial5.available()) serialEvent5();
    if (Serial6.available()) serialEvent6();
    if (Serial7.available()) serialEvent7();
    if (Serial8.available()) serialEvent8();
}
}  // namespace rcj_fw

imu::Vector<3> Adafruit_BNO055::getVector(adafruit_vector_type_t type) {
    imu::Vector<3> v;
    if (type == VECTOR_EULER) v.x() = shim::heading_deg;
    return v;
}
