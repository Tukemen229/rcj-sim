// お手本の「どこかのチームの実機プログラム」。rcj-sim の中では、このファイルを書き換えずに動かす。
//   ボールセンサーの基板 … Serial2 に [0xFF, 角度 / 2, 強さ] を送ってくる（見えないときは角度が 255）
//   ラインセンサー 8 個 … A0〜A7（正面から時計回りに 45 度ずつ）。500 より大きければ白線
//   IMU（BNO055）、4 輪のモーター（lib/Motor）、キッカー（10 番ピン。HIGH で蹴る）
//   ドリブラー … 12 番ピンの ESC（Servo で 1000µs = 止める、1300µs = 回す）
#include <Adafruit_BNO055.h>
#include <Arduino.h>
#include <Servo.h>

#include "Motor.h"

Adafruit_BNO055 bno(55, 0x28, &Wire);
Motor motor;

const int kLinePins[8] = {A0, A1, A2, A3, A4, A5, A6, A7};
const int kKickPin = 10;
const int kCatchPin = 11;  // 正面のボール保持センサー（LOW でボールあり）
const int kDribblePin = 12;
Servo dribbler;

int ballAngle = -1;  // 正面 0、時計回り。見えなければ -1
int ballStrength = 0;
float startHeading = 0;
unsigned long kickedAt = 0;
float escapeAngle = 0;  // 白線から逃げる向き
unsigned long escapeUntil = 0;

float heading() {
    sensors_event_t e;
    bno.getEvent(&e);
    float h = e.orientation.x - startHeading;
    while (h > 180) h -= 360;
    while (h < -180) h += 360;
    return h;
}

void setup() {
    Serial2.begin(115200);
    bno.begin();
    motor.begin();
    pinMode(kKickPin, OUTPUT);
    pinMode(kCatchPin, INPUT_PULLUP);
    dribbler.attach(kDribblePin);
    dribbler.writeMicroseconds(1000);  // 止める
    delay(1000);
    sensors_event_t e;
    bno.getEvent(&e);
    startHeading = e.orientation.x;
}

// ボール基板から届いたものを読む（Teensy は loop() のあとに呼んでくれる）
void serialEvent2() {
    while (Serial2.available() >= 3) {
        if (Serial2.read() != 0xFF) continue;
        int a = Serial2.read();
        int s = Serial2.read();
        ballAngle = a == 255 ? -1 : a * 2;
        ballStrength = s;
    }
}

void loop() {
    float turn = -heading() * 1.5;  // 正面を向き続ける

    // 白線を踏んだら、踏んだセンサーと反対の向きへ 0.3 秒逃げる
    float lx = 0, ly = 0;
    for (int i = 0; i < 8; i++) {
        if (analogRead(kLinePins[i]) > 500) {
            lx += cos(radians(i * 45));
            ly += sin(radians(i * 45));
        }
    }
    if (lx != 0 || ly != 0) {
        escapeAngle = degrees(atan2(ly, lx)) + 180;
        escapeUntil = millis() + 300;
    }
    if (millis() < escapeUntil) {
        motor.drive(escapeAngle, 255, turn);
        return;
    }

    // ボールを持っているか、正面の近くにあればドリブラーを回す
    float front = ballAngle > 180 ? ballAngle - 360 : ballAngle;
    bool near = digitalRead(kCatchPin) == LOW || (ballAngle >= 0 && abs(front) < 30 && ballStrength > 60);
    dribbler.writeMicroseconds(near ? 1300 : 1000);

    // 持っていて、正面を向いていれば蹴る（蹴るときはドリブラーを止める）
    digitalWrite(kKickPin, LOW);
    if (digitalRead(kCatchPin) == LOW && abs(heading()) < 15 && millis() - kickedAt > 1000) {
        dribbler.writeMicroseconds(1000);
        digitalWrite(kKickPin, HIGH);
        kickedAt = millis();
    }

    if (ballAngle < 0) {
        motor.drive(0, 0, turn);
        return;
    }
    // ボールの後ろへ回り込む: 正面に近ければまっすぐ、横や後ろなら大きく回る
    float a = ballAngle > 180 ? ballAngle - 360 : ballAngle;
    float offset = abs(a) < 15 ? 0 : (a > 0 ? 1 : -1) * min(90.0f, abs(a) * (ballStrength > 60 ? 1.0f : 0.5f));
    motor.drive(a + offset, 140, turn);  // 速すぎると、白線を見てから止まるまでに外へ出てしまう
}
