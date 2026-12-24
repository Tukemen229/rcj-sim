// examples/firmware/robot（お手本の「どこかのチームの実機プログラム」）を rcj-sim で動かすつなぎ役。
// 自分のチームの基板に合わせて書き換えて使う。書き方は docs/firmware-bridge.md
//
// やること:
//   rcj_setup … ピンの初期の値を決めて、実機の setup() を呼ぶ
//   rcj_loop  … センサーの値を「基板に届くはずの形」にして渡し、実機の loop() を 1 回呼んで、モーター・キッカー・ドリブラーのピンを読む
#include <rcj_firmware.h>

#include <vector>

namespace {

// ---- この基板の約束（実機のプログラムと合わせる） ----
const int kLinePins[8] = {A0, A1, A2, A3, A4, A5, A6, A7};  // ラインセンサー: 正面から時計回りに 45 度ずつ
const int kDirPins[4] = {2, 4, 6, 8};                        // モーター: 向きのピン（HIGH = 正転）
const int kPwmPins[4] = {3, 5, 7, 9};                        //          速さのピン（0〜255）
const int kKickPin = 10;                                     // キッカー（HIGH で蹴る）
const int kCatchPin = 11;                                    // 保持センサー（LOW でボールあり）
const int kDribblePin = 12;                                  // ドリブラーの ESC（Servo。1100µs より大きければ回している）

// ラインセンサー k が受け持つ、シミュレーターのラインセンサーの番号（k の位置から ±22.5 度の中のもの。
// 実機の 8 個より細かく並んでいるので、間をすり抜けないよう、どれかが白線なら k も白線とする）
std::vector<int> lineOf[8];
int lastKick = LOW;

}  // namespace

RCJ_EXPORT const char* rcj_name(void) { return "Firmware Example"; }

RCJ_EXPORT void rcj_setup(const RcjRobotInfo* info) {
    // シミュレーターのロボットのラインセンサー（info->line_angle_deg）を、実機の 8 個に分けておく
    for (int k = 0; k < 8; k++) {
        lineOf[k].clear();
        for (int i = 0; i < info->line_count; i++)
            if (std::fabs(std::remainder(info->line_angle_deg[i] - k * 45.0, 360.0)) < 22.5) lineOf[k].push_back(i);
    }
    rcj_fw::setTime(0);
    rcj_fw::setHeading(0);
    rcj_fw::setDigital(kCatchPin, HIGH);  // ボールなし
    setup();  // 実機の setup()
}

RCJ_EXPORT void rcj_loop(const RcjSensors* s, RcjCommand* c) {
    // 時刻とコンパス
    rcj_fw::setTime(s->time_ms);
    rcj_fw::setHeading(s->heading_deg);

    // ボールセンサーの基板: Serial2 に [0xFF, 角度 / 2, 強さ]（見えないときは角度が 255）
    uint8_t ball[3] = {0xFF, 255, 0};
    if (s->ball_found) {
        ball[1] = (uint8_t)(s->ball_angle / 2);
        ball[2] = (uint8_t)s->ball_strength;
    }
    Serial2.feed(ball, 3);

    // ラインセンサー: 白線なら 900、緑なら 100（実機は 500 より大きければ白線）
    for (int k = 0; k < 8; k++) {
        bool white = false;
        for (int i : lineOf[k]) white = white || s->line[i];
        rcj_fw::setAnalog(kLinePins[k], white ? 900 : 100);
    }

    // 保持センサー
    rcj_fw::setDigital(kCatchPin, s->ball_caught ? LOW : HIGH);

    // 実機の loop() を 1 回まわし、届いたシリアルを読む serialEvent も呼ぶ（Teensy と同じ順）
    loop();
    rcj_fw::runSerialEvents();

    // モーター: 向きのピンと速さのピンから、-255〜255 に戻す。
    // 実機の Motor と同じく「プラスで時計回りに回す向き」なので、そのまま渡せる（配線が逆なら、ここで符号を変える）
    for (int i = 0; i < 4; i++) c->motor[i] = (rcj_fw::digital(kDirPins[i]) == HIGH ? 1 : -1) * rcj_fw::pwm(kPwmPins[i]);

    // キッカー: ピンが LOW から HIGH になったコマで蹴る
    int kick = rcj_fw::digital(kKickPin);
    c->kick = kick == HIGH && lastKick != HIGH;
    lastKick = kick;

    // ドリブラー: ESC に送っているパルス幅で判断する（止める 1000µs、回す 1300µs）。
    // ドリブラーの無いロボットは、この行を消す（c->dribble は 0 のまま）
    c->dribble = rcj_fw::servoUs(kDribblePin) > 1100;
}
