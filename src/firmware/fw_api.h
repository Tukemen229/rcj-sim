// シミュレーター本体と、実機プログラムを入れた共有ライブラリの間でやり取りする形。
// 入力は「センサーが見ているもの」を意味のある値で渡し、バイト列への変換は共有ライブラリの中のつなぎ役が行う。
#pragma once

extern "C" {

struct FwInput {
    double time_ms;       // 試合開始からの時間

    int ball_found;       // IR ボールセンサー
    int ball_angle;       // 0〜359（正面 0・時計回り）
    int ball_strength;    // 1〜255

    double heading_deg;   // コンパス: 起動時を 0 として -180〜180
    unsigned line_bits;   // リング状ラインセンサー 32 個。i ビット目が角度 i * 11.25 度

    int caught;           // 正面の保持センサーがボールを見ているか

    // ゴールと中央の方向（ロボットから見た角度 0〜360）と距離 [m]
    double own_goal_angle, own_goal_dist;
    double opp_goal_angle, opp_goal_dist;
    double center_angle;

    // 前カメラに映ったボール
    int cam_ball_seen;
    double cam_ball_angle;  // 正面 0、右がプラス
    double cam_ball_dist;   // [m]

    // カメラに映ったゴール（ロボットの陰になった部分は除いてある）
    int front_goal_seen;         // 前カメラ: 相手ゴール
    double front_goal_angle;     // 映った部分の真ん中（正面 0、右がプラス）
    double front_goal_width_deg; // 映った部分の幅
    int back_goal_seen;          // 後ろカメラ: 自ゴール
    double back_goal_angle;      // 映った部分の真ん中（0〜360）

    // カメラの視野角（左右あわせて [度]）
    double front_cam_fov_deg;
    double back_cam_fov_deg;

    // 距離を送る全方位カメラで、距離の値が 200 になる本当の距離 [m]
    // （この構造体に足すものは末尾に足す。前にビルドした版の実機プログラムもそのまま読めるように）
    double omni_dist200_m;
};

struct FwOutput {
    double motor[4];  // -255〜255。シミュレーターの約束（4 つともプラスで右旋回）に直した値
    int kick;         // このコマでキッカーが作動した
    int dribble;      // ドリブラーが回っている
    int state;        // 実機プログラムの状態番号（Attack の A / Defence の defence_step）
};

// 実機の UI 基板で選ぶ役割の番号（UI::getRole() が返す値）
enum { FW_ROLE_ATTACK = 3, FW_ROLE_DEFENCE = 4 };

// own_goal_is_blue: 自ゴールが青なら 1、role: FW_ROLE_ATTACK か FW_ROLE_DEFENCE（どちらも実機の UI で選ぶもの）
// 共有ライブラリの外から呼べるのは、この 3 つだけ（ほかの関数の名前は外から見えないようにしてある）
#if defined(_WIN32)
#define FW_EXPORT __declspec(dllexport)
#else
#define FW_EXPORT __attribute__((visibility("default")))
#endif
FW_EXPORT void fw_setup(int own_goal_is_blue, int role);
FW_EXPORT void fw_loop(const FwInput* in, FwOutput* out);
FW_EXPORT const char* fw_name();

}  // extern "C"
