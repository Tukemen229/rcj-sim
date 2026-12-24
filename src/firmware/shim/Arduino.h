// Teensy 4.1 の Arduino 環境の代役。実機プログラムを無改造でパソコン上でコンパイルするためのもの。
// 時間・ピン・シリアルの中身は shim.cpp にあり、つなぎ役がシミュレーターの値を流し込む。
#pragma once
#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdarg>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <type_traits>
#include <utility>

#include "WString.h"

typedef uint8_t byte;
typedef bool boolean;

#define HIGH 1
#define LOW 0
#define INPUT 0
#define OUTPUT 1
#define INPUT_PULLUP 2
#define INPUT_PULLDOWN 3
#define OUTPUT_OPENDRAIN 4
#define INPUT_DISABLE 5
#define DEC 10
#define HEX 16
#define OCT 8
#define BIN 2
#define LSBFIRST 0
#define MSBFIRST 1
#define LED_BUILTIN 13

#ifndef PI
#define PI 3.1415926535897932384626433832795
#endif
#define HALF_PI 1.5707963267948966192313216916398
#define TWO_PI 6.283185307179586476925286766559
#define DEG_TO_RAD 0.017453292519943295769236907684886
#define RAD_TO_DEG 57.295779513082320876798154814105
#define radians(deg) ((deg) * DEG_TO_RAD)
#define degrees(rad) ((rad) * RAD_TO_DEG)
#define constrain(amt, low, high) ((amt) < (low) ? (low) : ((amt) > (high) ? (high) : (amt)))
// Teensy のコアと同じく、型を問わず使える abs（実機コードは float にも abs を使っている）。
// どのコンパイラ（Visual Studio も）でも通るよう、テンプレートで書く
template <class T> inline T rcj_abs_(T x) { return x > 0 ? x : -x; }
#define abs(x) rcj_abs_(x)

// Arduino の min / max（型が違っていても使える。Teensy のコアと同じく、小さいほう・大きいほうの型に合わせる）
template <class A, class B> inline typename std::common_type<A, B>::type min(A a, B b) { return b < a ? b : a; }
template <class A, class B> inline typename std::common_type<A, B>::type max(A a, B b) { return a < b ? b : a; }

// Teensy と同じ map。x が整数なら整数で計算して四捨五入し、小数なら小数のまま返す
template <class T, class A, class B, class C, class D> auto map(T x, A in_min, B in_max, C out_min, D out_max) {
    if constexpr (std::is_floating_point<T>::value) {
        return (x - (T)in_min) * ((T)out_max - (T)out_min) / ((T)in_max - (T)in_min) + (T)out_min;
    } else {
        const int64_t in_range = (int64_t)in_max - (int64_t)in_min, out_range = (int64_t)out_max - (int64_t)out_min;
        if (in_range == 0) return (long)(out_min + out_range / 2);
        const int64_t num = ((int64_t)x - (int64_t)in_min) * out_range + (out_range >= 0 ? in_range / 2 : -(in_range / 2));
        int64_t result = num / in_range + (int64_t)out_min;
        // 割り算は 0 に近いほうへ切り捨てるので、出力の範囲の外側（手前）に出るぶんを 1 つずらす
        if (out_range >= 0 && in_range * num < 0) result--;
        if (out_range < 0 && in_range * num >= 0) result++;
        return (long)result;
    }
}

// ビットとバイトの小道具（本物はマクロ。ほかの名前とぶつからないよう、代役では関数にしてある）
typedef unsigned int word;
inline uint16_t makeWord(uint16_t w) { return w; }
inline uint16_t makeWord(uint8_t high, uint8_t low) { return (uint16_t)(high << 8 | low); }
#define word(...) makeWord(__VA_ARGS__)
template <class T> inline T sq(T x) { return x * x; }
inline uint8_t lowByte(uint32_t w) { return (uint8_t)(w & 0xFF); }
inline uint8_t highByte(uint32_t w) { return (uint8_t)(w >> 8 & 0xFF); }
inline uint32_t bit(int b) { return (uint32_t)1 << b; }
template <class T> inline int bitRead(const T& value, int b) { return (int)(value >> b & 1); }
template <class T> inline void bitSet(T& value, int b) { value = (T)(value | (T)((T)1 << b)); }
template <class T> inline void bitClear(T& value, int b) { value = (T)(value & (T)~((T)1 << b)); }
template <class T> inline void bitWrite(T& value, int b, int on) { on ? bitSet(value, b) : bitClear(value, b); }

// 乱数。種（randomSeed）を決めなければ、毎回同じ並びになる
void randomSeed(uint32_t seed);
long random(long max);            // 0 以上 max 未満
long random(long min, long max);  // min 以上 max 未満

// メモリの置き場所の指定（代役では意味がない）
#define PROGMEM
#define DMAMEM
#define EXTMEM
#define FASTRUN
#define FLASHMEM
#define pgm_read_byte(p) (*(const uint8_t*)(p))
#define pgm_read_word(p) (*(const uint16_t*)(p))
#define pgm_read_dword(p) (*(const uint32_t*)(p))
#define pgm_read_float(p) (*(const float*)(p))

// アナログピンの番号（Teensy 4.1 と同じ並び）
enum { A0 = 14, A1, A2, A3, A4, A5, A6, A7, A8, A9, A10, A11, A12, A13, A14 = 38, A15, A16, A17 };

uint32_t millis();
uint32_t micros();
void delay(uint32_t ms);            // 何もしない（シミュレーターの時間は外から進む）
void delayMicroseconds(uint32_t us);
void pinMode(int pin, int mode);
void digitalWrite(int pin, int value);
int digitalRead(int pin);
int analogRead(int pin);
void analogWrite(int pin, int value);
void analogWriteFrequency(int pin, float hz);
#define digitalWriteFast digitalWrite  // Teensy の速い読み書き（代役では普通の読み書きと同じ）
#define digitalReadFast digitalRead
void digitalToggle(int pin);
#define digitalToggleFast digitalToggle
// 割り込み。つなぎ役が rcj_fw::setDigital() でピンの値を変えた瞬間に、登録した関数が呼ばれる
#define FALLING 2
#define RISING 3
#define CHANGE 4
#define digitalPinToInterrupt(pin) (pin)
void attachInterrupt(int pin, void (*fn)(), int mode);
void detachInterrupt(int pin);
inline void interrupts() {}  // 実機の loop() の途中に割り込むことは無いので、止める・戻すは何もしなくてよい
inline void noInterrupts() {}
inline void __enable_irq() {}
inline void __disable_irq() {}
// 細かさの設定（代役では何もしない。analogRead の値はつなぎ役が決め、analogWrite の値は書いたまま渡す）
inline void analogReadResolution(unsigned) {}
inline void analogReadAveraging(unsigned) {}
inline uint32_t analogWriteResolution(uint32_t) { return 8; }
inline void tone(int, unsigned, uint32_t = 0) {}  // 音は出さない
inline void noTone(int) {}
inline uint32_t pulseIn(int, int, uint32_t = 1000000) { return 0; }  // 待たずに「来なかった」を返す
inline void yield() {}

// シリアルの形式（代役では見ない）
#define SERIAL_8N1 0x00
#define SERIAL_7E1 0x02
#define SERIAL_7O1 0x03
#define SERIAL_8E1 0x06
#define SERIAL_8O1 0x07

// シリアル通信の代役。受信バッファにシミュレーターがバイト列を積み、実機コードがそれを読む。
// 送信（write / print）は捨てる。実機は続きが届くまで少し待つ関数も、代役は待たずに、届いているぶんだけで返す。
class HardwareSerial {
public:
    void begin(unsigned long, int = SERIAL_8N1) {}
    void end() {}
    void setRX(int) {}
    void setTX(int) {}
    void setTimeout(unsigned long) {}
    void addMemoryForRead(void*, size_t) {}
    void addMemoryForWrite(void*, size_t) {}
    void flush() {}               // 送り終わるのを待つ（代役では何もしない。届いたものは消えない）
    void clear() { rx.clear(); }  // 届いたものを捨てる
    int available() { return (int)rx.size(); }
    int read() {
        if (rx.empty()) return -1;
        uint8_t b = rx.front();
        rx.pop_front();
        return b;
    }
    int peek() { return rx.empty() ? -1 : rx.front(); }
    size_t readBytes(uint8_t* buf, size_t n) {  // 実機はタイムアウトまで待つが、代役は届いているぶんだけ読む
        size_t i = 0;
        for (; i < n && !rx.empty(); i++) buf[i] = (uint8_t)read();
        return i;
    }
    size_t readBytes(char* buf, size_t n) { return readBytes((uint8_t*)buf, n); }
    // 区切りの文字まで読む。区切りは読み捨てて、返すものには入れない
    size_t readBytesUntil(char end, uint8_t* buf, size_t n) {
        size_t i = 0;
        while (i < n && !rx.empty()) {
            uint8_t b = (uint8_t)read();
            if (b == (uint8_t)end) break;
            buf[i++] = b;
        }
        return i;
    }
    size_t readBytesUntil(char end, char* buf, size_t n) { return readBytesUntil(end, (uint8_t*)buf, n); }
    String readString() {
        String s;
        while (!rx.empty()) s += (char)read();
        return s;
    }
    String readStringUntil(char end) {
        String s;
        while (!rx.empty()) {
            char c = (char)read();
            if (c == end) break;
            s += c;
        }
        return s;
    }
    // 数でない文字を読み飛ばしてから、数を読む。無ければ 0
    long parseInt() { return std::strtol(readNumber(false).c_str(), nullptr, 10); }
    float parseFloat() { return std::strtof(readNumber(true).c_str(), nullptr); }

    int availableForWrite() { return 63; }
    size_t write(uint8_t) { return 1; }
    size_t write(int) { return 1; }
    size_t write(unsigned) { return 1; }
    size_t write(long) { return 1; }
    size_t write(unsigned long) { return 1; }
    size_t write(const char* s) { return s ? std::strlen(s) : 0; }
    size_t write(const char*, size_t n) { return n; }
    size_t write(const uint8_t*, size_t n) { return n; }
    template <class T> size_t print(const T&) { return 0; }
    template <class T> size_t print(const T&, int) { return 0; }
    template <class T> size_t println(const T&) { return 0; }
    template <class T> size_t println(const T&, int) { return 0; }
    size_t println() { return 0; }
    int printf(const char* format, ...) {  // 送ったはずの文字数を返す
        va_list args;
        va_start(args, format);
        int n = std::vsnprintf(nullptr, 0, format, args);
        va_end(args);
        return n;
    }
    explicit operator bool() const { return true; }

    // シミュレーター側から受信データを積む。読まれないまま溜まったら古いほうから捨てる
    void feed(const uint8_t* data, size_t n) {
        for (size_t i = 0; i < n; i++) rx.push_back(data[i]);
        while (rx.size() > 256) rx.pop_front();
    }

private:
    std::string readNumber(bool fraction) {
        while (!rx.empty() && peek() != '-' && !std::isdigit(peek())) read();
        std::string s;
        bool dot = false;
        while (!rx.empty()) {
            int c = peek();
            if (c == '.' && fraction && !dot) dot = true;
            else if (!std::isdigit(c) && !(c == '-' && s.empty())) break;
            s += (char)read();
        }
        return s;
    }
    std::deque<uint8_t> rx;
};
typedef HardwareSerial Stream;  // ポートを Stream& や Print& で受け取るライブラリのため
typedef HardwareSerial Print;

extern HardwareSerial Serial, Serial1, Serial2, Serial3, Serial4, Serial5, Serial6, Serial7, Serial8;
// データが届いたときに呼ばれる関数（書いていなければ何もしない）。呼ぶのはつなぎ役（rcj_fw::runSerialEvents()）
void serialEvent();
void serialEvent1();
void serialEvent2();
void serialEvent3();
void serialEvent4();
void serialEvent5();
void serialEvent6();
void serialEvent7();
void serialEvent8();
namespace rcj_fw {
void runSerialEvents();
}

// Teensy 4 の故障記録（CrashReport）。シミュレーターでは故障しないので、いつも「記録なし」
struct CrashReportClass {
    explicit operator bool() const { return false; }
};
extern CrashReportClass CrashReport;

// Teensy 4 のリセット原因のレジスタ。いつも「普通に電源が入った」（ビット 0）を返す
extern uint32_t shim_SRC_SRSR;
#define SRC_SRSR shim_SRC_SRSR

#include "elapsedMillis.h"  // 本物の Teensy と同じく、Arduino.h だけで使える
