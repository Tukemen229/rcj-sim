// Teensy / Arduino の代役（src/firmware/shim）のテスト。実機のプログラムがよく使う関数が、本物の Teensy と同じ値を返すかを確かめる。
// 実機のプログラムと同じように、Arduino.h だけを include して書く
#include <Arduino.h>
#include <EEPROM.h>
#include <SPI.h>
#include <Wire.h>

#include <cstdio>

#include "rcj_firmware.h"

// 実機のプログラムの代わり（rcj_firmware.h が使う）
void setup() {}
void loop() {}

static int isrCount = 0;
static void countIsr() { isrCount++; }

static int failures = 0;
#define CHECK(cond)                                                \
    do {                                                           \
        if (!(cond)) {                                             \
            std::printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond); \
            failures++;                                            \
        }                                                          \
    } while (0)

int main() {
    {   // map: Teensy と同じく、整数なら四捨五入、小数なら小数のまま返す
        CHECK(map(512, 0, 1023, 0, 255) == 128);
        CHECK(map(0, 0, 1023, 5, 25) == 5);
        CHECK(map(1023, 0, 1023, 5, 25) == 25);
        CHECK(map(90, 0, 180, 100, -100) == 0);
        CHECK(map(-90, -180, 180, 0, 360) == 90);
        CHECK(map(3, 5, 5, 0, 10) == 5);  // 入力の幅が 0 でも、割り算で落ちない
        CHECK(fabs(map(0.5f, 0, 1, -1, 1)) < 1e-6);
        CHECK(fabs(map(-45.0, -180, 180, -270, 270) + 67.5) < 1e-9);
    }
    {   // random: 決めた範囲（上の端は含まない）の値を返し、同じ種なら毎回同じ並びになる（対戦をやり直しても結果が変わらない）
        randomSeed(42);
        long first[50];
        bool varied = false;
        for (long& v : first) {
            v = random(10);
            CHECK(v >= 0 && v < 10);
            varied = varied || v != first[0];
        }
        CHECK(varied);
        randomSeed(42);
        for (long v : first) CHECK(random(10) == v);
        for (int i = 0; i < 50; i++) {
            long v = random(-5, 5);
            CHECK(v >= -5 && v < 5);
        }
        CHECK(random(0) == 0);
        CHECK(random(7, 7) == 7);
    }
    {   // ビットとバイトの小道具
        CHECK(sq(3) == 9);
        CHECK(sq(1.5) == 2.25);
        CHECK(highByte(0x1234) == 0x12 && lowByte(0x1234) == 0x34);
        CHECK(word(0x12, 0x34) == 0x1234);
        CHECK(bit(3) == 8);
        uint8_t b = 0;
        bitSet(b, 2);
        CHECK(b == 4 && bitRead(b, 2) == 1 && bitRead(b, 1) == 0);
        bitWrite(b, 0, 1);
        bitClear(b, 2);
        CHECK(b == 1);
        CHECK(fabs(TWO_PI - 2 * PI) < 1e-12 && fabs(HALF_PI * 2 - PI) < 1e-12);
    }
    {   // ピンの速い読み書きと、設定だけの関数
        pinMode(LED_BUILTIN, OUTPUT);
        pinMode(20, INPUT_PULLDOWN);
        digitalWrite(LED_BUILTIN, LOW);
        digitalToggle(LED_BUILTIN);
        CHECK(digitalReadFast(LED_BUILTIN) == HIGH);
        analogReadResolution(10);
        analogReadAveraging(4);
        analogWriteResolution(8);
        tone(5, 440);
        noTone(5);
        yield();
        CHECK(pulseIn(5, HIGH, 1000) == 0);  // 待たずに「来なかった」を返す
    }
    {   // String: 作る・つなぐ・比べる・探す・数にする
        String s = "ball";
        s += ':';
        s += 90;
        CHECK(s == "ball:90" && s.length() == 7);
        CHECK(String("a") + 1 + 'b' + 2.5 + "c" == "a1b2.50c");
        CHECK("x=" + String(3) == "x=3");
        CHECK(String(3.14159, 3) == "3.142");
        CHECK(String(255, HEX) == "ff" && String(5, BIN) == "101" && String(-7) == "-7");
        CHECK(s.indexOf(':') == 4 && s.indexOf("zz") == -1);
        CHECK(s.substring(5).toInt() == 90 && s.substring(0, 4) == "ball");
        CHECK(String("12,34").substring(9) == "");  // 長さを越えても落ちない
        CHECK(String("1.5").toFloat() == 1.5f && String("abc").toInt() == 0);
        CHECK(s.startsWith("ball") && s.endsWith("90") && s != "ball");
        CHECK(s[0] == 'b' && s.charAt(99) == 0);
        String t = "  Hi  ";
        t.trim();
        t.toUpperCase();
        CHECK(t == "HI");
        t.replace("H", "ab");
        t.remove(0, 1);
        CHECK(t == "bI" && std::strcmp(t.c_str(), "bI") == 0);
        CHECK(String(F("flash")) == "flash");
    }
    {   // シリアルの送信は捨てるが、どの書き方でもビルドが通る
        Serial.begin(115200, SERIAL_8N1);
        CHECK(Serial.printf("%d,%s\n", 12, "ab") == 6);
        Serial.print(F("a"));
        Serial.println(String("b") + 1);
        Serial.println(3.14, 1);
        Serial.write(0);
        Serial.write('a');
        Serial.write("abc");
        Serial.flush();
        Serial.setTimeout(10);
        CHECK(Serial.availableForWrite() > 0);
        HardwareSerial& port = Serial1;  // ポートを引数で受け取るライブラリのため
        Stream& stream = port;
        CHECK(stream.available() == 0);
    }
    {   // シリアルの受信: 文字で送られてくる基板（"90,120\n" など）を読む。足りなくても待たない
        auto send = [](const char* text) { Serial3.feed((const uint8_t*)text, std::strlen(text)); };
        send("a-90,120\n");
        CHECK(Serial3.parseInt() == -90);
        CHECK(Serial3.parseInt() == 120);
        CHECK(Serial3.read() == '\n');
        CHECK(Serial3.parseInt() == 0);
        send("x1.25 ");
        CHECK(Serial3.parseFloat() == 1.25f);
        Serial3.clear();
        CHECK(Serial3.available() == 0);
        send("ang,12\nrest");
        CHECK(Serial3.readStringUntil(',') == "ang");
        char buf[8] = {0};
        CHECK(Serial3.readBytesUntil('\n', buf, 7) == 2 && String(buf) == "12");
        CHECK(Serial3.readString() == "rest");
        CHECK(Serial3.readStringUntil('\n') == "");
    }
    {   // String は、数や文字からそのまま代入できる（本物と同じ）
        String s = 5;
        CHECK(s == "5");
        s = 'c';
        CHECK(s == "c");
        s = 1.5;
        CHECK(s == "1.50");
    }
    {   // elapsedMillis: シミュレーターの時刻で進むタイマー（include しなくても使える）
        rcj_fw::setTime(1000);
        elapsedMillis t;
        elapsedMicros u;
        rcj_fw::setTime(1250);
        CHECK(t == 250 && t > 200);
        CHECK(u == 250000);
        t = 0;
        CHECK(t == 0);
        t += 40;
        CHECK(t == 40);
        rcj_fw::setTime(1300);
        CHECK(t == 90);
    }
    {   // 割り込み: つなぎ役がピンの値を変えた瞬間に、登録した関数が呼ばれる
        rcj_fw::setDigital(30, LOW);
        attachInterrupt(digitalPinToInterrupt(30), countIsr, RISING);
        rcj_fw::setDigital(30, HIGH);
        rcj_fw::setDigital(30, HIGH);  // 変わっていなければ呼ばれない
        CHECK(isrCount == 1);
        rcj_fw::setDigital(30, LOW);
        CHECK(isrCount == 1);
        attachInterrupt(30, countIsr, FALLING);
        rcj_fw::setDigital(30, HIGH);
        CHECK(isrCount == 1);
        rcj_fw::setDigital(30, LOW);
        CHECK(isrCount == 2);
        attachInterrupt(30, countIsr, CHANGE);
        rcj_fw::setDigital(30, HIGH);
        rcj_fw::setDigital(30, LOW);
        CHECK(isrCount == 4);
        detachInterrupt(30);
        rcj_fw::setDigital(30, HIGH);
        CHECK(isrCount == 4 && digitalRead(30) == HIGH);
        noInterrupts();
        interrupts();
    }
    {   // I2C と SPI: 送信は捨て、受信は「何も届かない」。待ち続けずに先へ進める
        Wire.begin();
        Wire.beginTransmission(0x28);
        Wire.write(0x01);
        Wire.write((uint8_t)2);
        CHECK(Wire.endTransmission() == 0);
        CHECK(Wire.requestFrom(0x28, 6) == 0);
        CHECK(Wire.available() == 0 && Wire.read() == -1);
        SPI.begin();
        SPI.beginTransaction(SPISettings(1000000, MSBFIRST, SPI_MODE0));
        CHECK(SPI.transfer(0x55) == 0);
        SPI.endTransaction();
    }
    {   // INPUT_PULLUP のピンは、何もつながっていなければ HIGH（ボタンは押されていない）。つなぎ役が決めた値は変えない
        pinMode(40, INPUT_PULLUP);
        CHECK(digitalRead(40) == HIGH);
        rcj_fw::setDigital(40, LOW);
        CHECK(digitalRead(40) == LOW);
        rcj_fw::setDigital(41, LOW);  // setup() の前に決めた値
        pinMode(41, INPUT_PULLUP);
        CHECK(digitalRead(41) == LOW);
        pinMode(42, INPUT);
        CHECK(digitalRead(42) == LOW);
        pinMode(-1, INPUT_PULLUP);  // 範囲の外でも落ちない
    }
    {   // EEPROM: 書いた値を読める。書いていない所は、新品と同じ 255
        CHECK(EEPROM.read(10) == 255);
        EEPROM.write(10, 7);
        EEPROM.update(11, 8);
        CHECK(EEPROM.read(10) == 7 && EEPROM.read(11) == 8);
        float in = 1.5f, out = 0;
        EEPROM.put(100, in);
        EEPROM.get(100, out);
        CHECK(out == 1.5f);
        CHECK(EEPROM.read(-1) == 255 && EEPROM.read(1000000) == 255);  // 範囲の外でも落ちない
    }
    {   // メモリの置き場所の指定は、書いてあってもビルドが通る
        static const PROGMEM uint8_t table[2] = {3, 4};
        CHECK(pgm_read_byte(&table[1]) == 4);
        static DMAMEM int big[4];
        CHECK(big[0] == 0);
    }
    if (failures == 0) std::printf("all shim tests passed\n");
    return failures != 0;
}
