// ロボットの並べ方と、どの頭脳を載せるか
#pragma once
#include <algorithm>
#include <string>

#include "controllers/air_firmware.h"
#include "controllers/air_loader.h"
#include "controllers/plugin_brain.h"
#include "controllers/samples.h"
#include "sim/world.h"
#include "team.h"

namespace rcj {

// 開発用のビルドで、設定ファイルに「air@2026-12」（配る版の AIR の版）とあったら、いまのファイルを使う
inline std::string devCommit(const std::string& commit) { return isAirOpponentVersion(commit) ? "" : commit; }

inline std::unique_ptr<Controller> makeAttacker(const TeamBrain& brain, int team, const RobotShape& shape = World().defaultShape()) {
    if (brain.kind == Brain::Air) {
        // 開発用はその場でビルドしたもの、配る版は組み立て済みの対戦用
        if (auto c = airFirmwareSupported() ? makeAirFirmware(AirRole::Attack, team, AirSource::Dev, devCommit(brain.commit[0]))
                                            : makeAirOpponent(AirRole::Attack, team, brain.commit[0]))
            return c;
    }
    if (brain.kind == Brain::Plugin && !brain.plugin[0].empty()) {
        if (auto c = makePluginBrain(brain.plugin[0], team, false, shape, nullptr, brain.dir)) return c;
    }
    return makeSimpleAttacker();
}

inline std::unique_ptr<Controller> makeDefender(const TeamBrain& brain, int team, const RobotShape& shape = World().defaultShape()) {
    if (brain.kind == Brain::Air) {
        if (auto c = airFirmwareSupported() ? makeAirFirmware(AirRole::Defence, team, AirSource::Dev, devCommit(brain.commit[1]))
                                            : makeAirOpponent(AirRole::Defence, team, brain.commit[1]))
            return c;
    }
    if (brain.kind == Brain::Plugin && !brain.plugin[1].empty()) {
        if (auto c = makePluginBrain(brain.plugin[1], team, true, shape, nullptr, brain.dir)) return c;
    }
    return makeSimpleDefender();
}

// 1 チームぶんを置く。count は 0〜2。1 台のときは defenderFirst で役割を選ぶ。
// 2 台のときは両方置き、defenderFirst なら先にディフェンスを登録する（順番が変わるだけ）
inline void addTeam(World& w, int team, int count, const TeamBrain& brain = Brain::Sample, bool defenderFirst = false) {
    const double sgn = team == 0 ? -1.0 : 1.0;  // チーム 0 は -x 側が自陣
    const char* a = team == 0 ? "A0" : "A1";
    const char* d = team == 0 ? "D0" : "D1";
    count = std::clamp(count, 0, 2);
    // 1 台置く。形と速さはチームの設定から（設定が無ければ Params の値）
    auto place = [&](int role, Vec2 pos, const char* label) {
        const RobotSetup& rs = brain.robot[role];
        RobotShape shape = rs.custom_shape ? rs.shape : w.defaultShape();
        // ダブルアタッカーなら、ディフェンスの機体もアタッカーの頭脳で動かす
        const bool attack = role == 0 || brain.double_attacker;
        Robot& r = w.addRobot(team, pos, attack ? makeAttacker(brain, team, shape) : makeDefender(brain, team, shape), label);
        r.shape = shape;
        r.max_wheel_speed = rs.max_wheel_speed;
        r.max_accel = rs.max_accel;
        r.max_brake = rs.max_brake;
        r.kick_speed = rs.kick_speed;
        r.delay = rs.delay;
        r.cam_delay = rs.cam_delay;
        r.dribble_accel = rs.dribble_accel;
        r.front_cam_fov = rs.front_cam_fov;
        r.back_cam_fov = rs.back_cam_fov;
    };
    auto attacker = [&]() { place(0, {sgn * 0.25, 0.0}, a); };
    // ダブルアタッカーの 2 台目は、ゴール前ではなく自陣の少し前に置く
    auto defender = [&]() { place(1, brain.double_attacker ? Vec2{sgn * 0.50, 0.30} : Vec2{sgn * 0.80, 0.0}, d); };
    if (count == 0) return;
    if (defenderFirst) defender(); else attacker();
    if (count == 2) { if (defenderFirst) attacker(); else defender(); }
}

// 試合: 各チーム 1〜2 台（1 台ならアタッカーだけ）
// 1 台のチームは、blueDefender / yellowDefender が true ならディフェンスを置く
inline void setupMatch(World& w, int blue, int yellow, const TeamBrain& blueBrain = Brain::Sample,
                       const TeamBrain& yellowBrain = Brain::Sample, bool blueDefender = false, bool yellowDefender = false) {
    addTeam(w, 0, std::max(1, blue), blueBrain, blueDefender);
    addTeam(w, 1, std::max(1, yellow), yellowBrain, yellowDefender);
    w.kickoff();
}

// 右の欄の機体の一覧（A0, D0, A1, D1）から作る。4 台とも置き、無効の機体は disabled にしておく
// （あとでスイッチを切り替えても、試合を作り直さずに出し入れできる）。w.robots の並びは A0, D0, A1, D1
inline void setupSlots(World& w, const bool on[4], bool practice, const TeamBrain& blueBrain = Brain::Sample,
                       const TeamBrain& yellowBrain = Brain::Sample) {
    if (practice) {
        w.p.out_of_bounds_rule = false;
        w.p.pushing_rule = false;
        w.p.multiple_defense_rule = false;
        w.p.auto_lack_of_progress = false;
        w.p.goal_kickoff = false;  // ゴールに入っても何もしない（ボールはその場に残る）
    }
    addTeam(w, 0, 2, blueBrain, false);
    addTeam(w, 1, 2, yellowBrain, false);
    for (int i = 0; i < 4; i++) w.robots[i].disabled = !on[i];
    if (!practice) {
        w.kickoff();
        return;
    }
    const bool yellow = on[2] || on[3];
    // 青のアタッカーだけの練習は、後ろにあるボールへ回り込むところから始める
    if (!yellow && on[0] && !on[1]) w.setHome(0, {0.30, 0.0});
    w.kickoff();
    w.ball.pos = yellow ? Vec2{0.0, 0.0} : Vec2{-0.20, 0.25};
}

// 2 対 2（各チーム アタッカー 1 + ディフェンス 1）、頭脳はお手本
inline void setupTwoVsTwo(World& w) { setupMatch(w, 2, 2); }

// 練習: 審判なし。ゴールに入っても得点にならず、ボールも動かさない。
// 青は 1〜2 台（1 台なら defender で役割を選ぶ）、相手の黄は 0〜2 台（1 台なら yellowDefender で役割を選ぶ）。
// 最初に置いた青が軌跡の対象
inline void setupPractice(World& w, bool defender, int blue = 1, int yellow = 0, const TeamBrain& blueBrain = Brain::Sample,
                          const TeamBrain& yellowBrain = Brain::Sample, bool yellowDefender = false) {
    w.p.out_of_bounds_rule = false;
    w.p.pushing_rule = false;
    w.p.multiple_defense_rule = false;
    w.p.auto_lack_of_progress = false;
    w.p.goal_kickoff = false;  // ゴールに入っても何もしない（ボールはその場に残る）
    addTeam(w, 0, blue, blueBrain, defender);  // 青を置かない練習（黄だけ）もできる
    addTeam(w, 1, yellow, yellowBrain, yellowDefender);
    if (yellow == 0) {
        // 青だけの練習。アタッカー 1 台なら、後ろにあるボールへ回り込むところから始める
        if (!defender && blue <= 1) w.setHome(0, {0.30, 0.0});
        w.kickoff();
        w.ball.pos = {-0.20, 0.25};
    } else {
        // 相手がいる練習（アタッカー 対 ディフェンスなど）は、キックオフと同じ並びで、ボールは中央から
        w.kickoff();
        w.ball.pos = {0.0, 0.0};
    }
}

}  // namespace rcj
