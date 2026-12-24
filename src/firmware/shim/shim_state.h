// 代役の中身。つなぎ役（rcj_firmware.h を使うもの）がここへシミュレーターの値を書き、実機コードの出力を読む。
#pragma once
namespace shim {
extern double now_ms;       // millis() の元になる時刻
extern double heading_deg;  // IMU が返す向き（0〜360）
extern int analog_in[64];   // analogRead の返り値
extern int pwm_out[64];     // analogWrite された値
extern int digital[64];     // digitalWrite された値（digitalRead でも返る）
extern int servo_us[64];    // Servo で書かれたパルス幅 [µs]（0 = 書かれていない）
// analogRead の返り値をその場で作る関数（ほかのピンの状態で値が変わる部品のため。-1 を返せば analog_in を使う）
extern int (*analog_hook)(int pin);
void setInput(int pin, int value);  // 外からピンの値を変える。変わり方が合えば、attachInterrupt の関数を呼ぶ
}  // namespace shim
