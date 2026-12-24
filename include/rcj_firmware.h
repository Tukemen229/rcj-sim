/*
 * 自分のチームの実機プログラム（Arduino / PlatformIO）を、書き換えずに rcj-sim で動かすための「つなぎ役」を書く道具。
 * 使い方は docs/firmware-bridge.md、お手本は examples/firmware/。C++ 専用。
 *
 * つなぎ役は、rcj_brain.h の rcj_setup() / rcj_loop() を書くファイル。
 *   - rcj_setup() で、実機の setup() を呼ぶ（電源を入れたところ）
 *   - rcj_loop() で、シミュレーターのセンサーの値を「自分の基板に届くはずの形」（シリアルのバイト列、ピンの値）にして渡し、
 *     実機の loop() を 1 回呼び、モーター・キッカー・ドリブラーのピンに書かれた値を読んで RcjCommand に入れる
 * 実機のプログラムからは、Teensy / Arduino の上で動いているように見える（Arduino の代役は src/firmware/shim/）。
 */
#ifndef RCJ_FIRMWARE_H
#define RCJ_FIRMWARE_H

#include <Arduino.h>

#include <cmath>

#include "rcj_brain.h"
#include "shim_state.h"

// 実機の main.cpp にあるもの
void setup();
void loop();

namespace rcj_fw {

// millis() / micros() の時刻 [ms]。rcj_loop() の最初に RcjSensors::time_ms などを入れる
inline void setTime(double ms) { shim::now_ms = ms; }

// IMU（BNO055）が返す向き。RcjSensors::heading_deg（-180〜180、時計回りがプラス）をそのまま渡せば、0〜360 に直して返す
inline void setHeading(double deg) {
    deg = std::fmod(deg, 360.0);
    shim::heading_deg = deg < 0 ? deg + 360.0 : deg;
}

// analogRead(pin) / digitalRead(pin) が返す値を決める（センサーの入力）。ピンの番号は 0〜63
inline void setAnalog(int pin, int value) {
    if (pin >= 0 && pin < 64) shim::analog_in[pin] = value;
}
// 値が変わったとき、実機が attachInterrupt(pin, …) で登録した関数があれば呼ぶ
inline void setDigital(int pin, int value) { shim::setInput(pin, value); }

// 実機のプログラムが analogWrite(pin, …) / digitalWrite(pin, …) で書いた値（モーターやキッカーの出力）
inline int pwm(int pin) { return pin >= 0 && pin < 64 ? shim::pwm_out[pin] : 0; }
inline int digital(int pin) { return pin >= 0 && pin < 64 ? shim::digital[pin] : 0; }
// 実機のプログラムが Servo（<Servo.h>）の write / writeMicroseconds で書いたパルス幅 [µs]（ドリブラーの ESC など）。
// 書かれていなければ 0
inline int servoUs(int pin) { return pin >= 0 && pin < 64 ? shim::servo_us[pin] : 0; }

// analogRead をその場で決める関数（マルチプレクサのように、ほかのピンの状態で値が変わる部品のため）。
// fn が -1 を返したピンは setAnalog() の値になる。nullptr でやめる
inline void onAnalogRead(int (*fn)(int pin)) { shim::analog_hook = fn; }

// Teensy と同じく、データが届いているシリアルの serialEvent()〜serialEvent8() を呼ぶ（実機の loop() のあとに呼ぶ）。
// 実機のプログラムに書いていないものは、何もしない
void runSerialEvents();

}  // namespace rcj_fw

#endif
