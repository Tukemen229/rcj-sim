// 連続対戦で、青と黄の組み合わせを丸ごと入れ替える
#pragma once
#include <utility>

namespace rcj {

// チームごとの設定（[0] = 青、[1] = 黄）と、機体ごとの設定（並びは A0, D0, A1, D1）を全部入れ替える。
// U は画面の設定（viewer_main.cpp の Ui）。チームごとの項目を足したら、ここにも足す
template <class U>
void swapSides(U& m) {
    std::swap(m.brain[0], m.brain[1]);
    std::swap(m.pick[0], m.pick[1]);
    std::swap(m.plugin[0], m.plugin[1]);
    std::swap(m.brainPick[0], m.brainPick[1]);
    std::swap(m.robot[0], m.robot[1]);
    std::swap(m.teamTitle[0], m.teamTitle[1]);
    std::swap(m.teamFile[0], m.teamFile[1]);
    std::swap(m.brainDir[0], m.brainDir[1]);  // 「run: コマンド」を動かすフォルダ
    std::swap(m.airSetup[0], m.airSetup[1]);  // AIR を選ぶ前の形と速さ
    std::swap(m.doubleAttacker[0], m.doubleAttacker[1]);
    for (int k = 0; k < 2; k++) std::swap(m.matchOn[k], m.matchOn[k + 2]);
    for (double* v : {m.robotSpeed, m.robotAccel, m.robotKick})
        for (int k = 0; k < 2; k++) std::swap(v[k], v[k + 2]);
}

}  // namespace rcj
