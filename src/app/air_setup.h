// 配る版で AIR（対戦用）を選んだときに、形と速さを AIR のものにする。ほかの頭脳に変えたら、選ぶ前の値に戻す
#pragma once
#include "team.h"

namespace rcj {

// AIR を選ぶ前の形と速さ（used が true の間だけ意味がある）
struct AirSetup {
    bool used = false;
    RobotSetup robot[2];
    double speed[2] = {}, accel[2] = {}, kick[2] = {};
};

// チーム t の 2 台の形と速さを変える。速さのスライダーも合わせる（書いていない速さは既定の値）。
// U は画面の設定（viewer_main.cpp の Ui）
template <class U>
void setRobots(U& ui, int t, const RobotSetup rs[2]) {
    const Params base;
    for (int r = 0; r < 2; r++) {
        const int slot = t * 2 + r;
        ui.robot[t][r] = rs[r];
        ui.robotSpeed[slot] = rs[r].max_wheel_speed > 0 ? rs[r].max_wheel_speed : base.max_wheel_speed;
        ui.robotAccel[slot] = rs[r].max_accel > 0 ? rs[r].max_accel : base.max_accel;
        ui.robotKick[slot] = rs[r].kick_speed > 0 ? rs[r].kick_speed : base.kick_speed;
    }
}

template <class U>
void enterAir(U& ui, int t, const TeamBrain& air) {
    AirSetup& before = ui.airSetup[t];
    if (!before.used) {
        for (int r = 0; r < 2; r++) {
            const int slot = t * 2 + r;
            before.robot[r] = ui.robot[t][r];
            before.speed[r] = ui.robotSpeed[slot];
            before.accel[r] = ui.robotAccel[slot];
            before.kick[r] = ui.robotKick[slot];
        }
        before.used = true;
    }
    setRobots(ui, t, air.robot);
}

template <class U>
void leaveAir(U& ui, int t) {
    AirSetup& before = ui.airSetup[t];
    if (!before.used) return;
    for (int r = 0; r < 2; r++) {
        const int slot = t * 2 + r;
        ui.robot[t][r] = before.robot[r];
        ui.robotSpeed[slot] = before.speed[r];
        ui.robotAccel[slot] = before.accel[r];
        ui.robotKick[slot] = before.kick[r];
    }
    before.used = false;
}

}  // namespace rcj
