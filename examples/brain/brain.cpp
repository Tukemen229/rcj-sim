// 差し込む頭脳のお手本（アタッカーとディフェンスの両方）。
// シミュレーターとのやり取りは rcj_brain.h の 3 つの関数だけ。Arduino の setup() / loop() と同じように書ける。
//
// 実機のプログラムを動かしたいときは、センサーを読む関数とモーターを回す関数を、
// 「実機ではピンから読む / シミュレーターでは RcjSensors から読む」ように切り替えられる形にしておくとよい。
#include <algorithm>
#include <cmath>

#include "rcj_brain.h"

namespace {

const double kPi = 3.14159265358979323846;

RcjRobotInfo robot;  // 置かれたときに教えてもらった、自分の役割や車輪の位置

double rad(double deg) { return deg * kPi / 180.0; }

// -180〜180 に直す
double wrap180(double deg) {
    deg = std::fmod(deg + 180.0, 360.0);
    if (deg < 0) deg += 360.0;
    return deg - 180.0;
}

// 「angle の方向へ speed で進み、turn だけ旋回する」をモーターの値に直す（オムニホイール）
void drive(RcjCommand* out, double angle, double speed, double turn) {
    for (int i = 0; i < robot.wheel_count; i++)
        out->motor[i] = std::sin(rad(angle - robot.wheel_angle_deg[i])) * speed + turn;
}

// 正面（相手ゴールの方向）を向き続けるための旋回量
double keepHeading(const RcjSensors* in) { return std::clamp(-1.5 * in->heading_deg, -60.0, 60.0); }

bool onLine(const RcjSensors* in) {
    for (int i = 0; i < robot.line_count; i++)
        if (in->line[i]) return true;
    return false;
}

// アタッカー: ボールの後ろへ回り込み、捉えたら相手ゴールへ運んで蹴る
void attacker(const RcjSensors* in, RcjCommand* out) {
    double turn = keepHeading(in);
    if (onLine(in)) {  // 白線を踏んだら、フィールドの中央へ戻る
        double own = rad(in->own_goal_angle), opp = rad(in->opp_goal_angle);
        double f = std::cos(own) * in->own_goal_dist + std::cos(opp) * in->opp_goal_dist;
        double r = std::sin(own) * in->own_goal_dist + std::sin(opp) * in->opp_goal_dist;
        out->state = 3;
        return drive(out, std::atan2(r, f) * 180.0 / kPi, 160, turn);
    }
    if (!in->ball_found) {
        out->state = 0;
        return drive(out, 0, 0, turn);
    }
    if (in->ball_caught) {
        out->state = 2;
        double goal = wrap180(in->opp_goal_angle);
        drive(out, goal, 200, turn);
        out->kick = in->kick_ready && std::fabs(goal) < 12;
        return;
    }
    // 近いほどボールの方向より大きく外へふくらんで、後ろへ回り込む
    out->state = 1;
    double ball = wrap180(in->ball_angle);
    double offset = std::fabs(ball) < 15 ? 0 : 70 * std::clamp((in->ball_strength - 25) / 45.0, 0.0, 1.0);
    drive(out, ball + (ball > 0 ? offset : -offset), 170, turn);
}

// ディフェンス: 自ゴールの前に立ち、ボールのある側へ横に動く
void defender(const RcjSensors* in, RcjCommand* out) {
    const double kStand = 0.36, kSide = 0.22;
    double g = rad(in->own_goal_angle);
    double front = -std::cos(g) * in->own_goal_dist, right = -std::sin(g) * in->own_goal_dist;  // ゴールから見た自分の位置
    double target = in->ball_found ? std::clamp(right + 0.5 * std::sin(rad(in->ball_angle)), -kSide, kSide) : 0;
    double ef = kStand - front, er = target - right;
    double err = std::sqrt(ef * ef + er * er);
    out->state = in->ball_found ? 1 : 0;
    drive(out, std::atan2(er, ef) * 180.0 / kPi, err < 0.01 ? 0 : std::min(220.0, err * 900), keepHeading(in));
    out->kick = in->ball_caught && in->kick_ready;
}

}  // namespace

RCJ_EXPORT const char* rcj_name(void) { return robot.role == RCJ_ROLE_DEFENDER ? "Example Defender" : "Example Attacker"; }

RCJ_EXPORT void rcj_setup(const RcjRobotInfo* info) { robot = *info; }

RCJ_EXPORT void rcj_loop(const RcjSensors* in, RcjCommand* out) {
    if (robot.role == RCJ_ROLE_DEFENDER) defender(in, out);
    else attacker(in, out);
}
