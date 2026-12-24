#include "Motor.h"

void Motor::begin() {
    for (int i = 0; i < 4; i++) {
        pinMode(dirPin_[i], OUTPUT);
        pinMode(pwmPin_[i], OUTPUT);
    }
}

void Motor::drive(float angle, float speed, float turn) {
    for (int i = 0; i < 4; i++) {
        // 正転で、上から見てロボットを時計回りに回す向きに地面を蹴る
        float v = sin(radians(angle - wheelDeg_[i])) * speed + turn;
        v = constrain(v, -255, 255);
        digitalWrite(dirPin_[i], v >= 0 ? HIGH : LOW);
        analogWrite(pwmPin_[i], (int)abs(v));
    }
}

void Motor::stop() { drive(0, 0, 0); }
