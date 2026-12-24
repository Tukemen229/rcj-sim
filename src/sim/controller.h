// ロボットの「頭脳」とシミュレーターの境目。
// シミュレーターは SensorData を渡し、頭脳は Command を返す。やり取りはこれだけ。
// （将来ほかの言語に対応するときも、この 2 つの構造体をやり取りすればよい）
//
// 角度の約束（AIR の実機プログラムと同じ）:
//   ロボットの正面が 0 度、時計回りがプラス。右 = 90、後ろ = 180、左 = 270。
#pragma once
#include <array>

namespace rcj {

struct SensorData {
    double time_ms = 0;  // 試合開始からの時間（実機の millis() に相当）

    // IR ボールセンサー
    bool ball_found = false;
    int ball_angle = 999;   // 0〜359。見えないときは 999
    int ball_strength = 0;  // 0〜255。近いほど大きい

    // コンパス: 起動時の向きを 0 として -180〜180。時計回りがプラス
    double heading_deg = 0;

    // リング状ラインセンサー。i 番は角度 i * 360 / line_count の位置。白線の上なら true
    int line_count = 32;
    std::array<bool, 64> line{};

    // 車輪の数と、i 番の車輪の位置の角度（Command の motor[i] がこの車輪）。ロボットの形の設定で変わる
    int wheel_count = 4;
    std::array<double, 8> wheel_angle_deg{45, 135, 225, 315};

    // 全方位カメラ相当: ゴールの方向（0〜360）と距離 [m]
    double own_goal_angle = 180;
    double own_goal_dist = 0;
    double opp_goal_angle = 0;
    double opp_goal_dist = 0;

    // 前カメラに映ったボール（正面 ±30 度・近距離だけ見える）
    // カメラの視野角（左右あわせて [度]）。実機プログラムへ画素の値で渡すときの換算に使う
    double front_cam_fov_deg = 60;
    double back_cam_fov_deg = 100;
    // 距離を送る全方位カメラで、距離の値が 200 になる本当の距離 [m]（実機プログラムへ値で渡すときの換算に使う）
    double omni_dist200_m = 0.40;
    bool cam_ball_seen = false;
    double cam_ball_angle = 0;  // 正面 0、右がプラス
    double cam_ball_dist = 0;   // [m]

    // カメラに映ったゴール（視野の外や、ロボットの陰になった部分は映らない）。
    // 一部だけ隠れて 2 つに分かれたときは、広く見えているほうを映ったゴールとする
    bool front_goal_seen = false;      // 前カメラ: 相手ゴール
    double front_goal_angle = 0;       // 映った部分の真ん中（正面 0、右がプラス、-180〜180）
    double front_goal_width_deg = 0;   // 映った部分の幅 [度]
    bool back_goal_seen = false;       // 後ろカメラ: 自ゴール
    double back_goal_angle = 180;      // 映った部分の真ん中（正面 0・時計回り、0〜360）

    bool ball_caught = false;  // 正面の保持センサー
    bool kick_ready = false;   // キッカーの充電が済んでいるか
};

struct Command {
    // モーター値 -255〜255。i 番の車輪は SensorData の wheel_angle_deg[i] の位置（既定は 45, 135, 225, 315 度）にあり、
    // プラスでロボットを時計回りに回す向きに地面を蹴る（全部プラスなら右旋回）。
    std::array<double, 8> motor{};
    bool kick = false;
    bool dribble = false;  // ドリブラーを回す。正面に捉えたボールを離しにくくなる
};

class Controller {
public:
    virtual ~Controller() = default;
    virtual const char* name() const = 0;
    virtual Command update(const SensorData& s) = 0;
    // 頭脳の内部状態を表す番号（表示用）。無ければ -1
    virtual int debugState() const { return -1; }
};

}  // namespace rcj
