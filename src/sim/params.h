// フィールドの寸法と、ロボット・ボールの性質をまとめた設定
// 単位はすべて m / 秒 / kg。「仮」と書いた値は実機を測って合わせる前提の値。
#pragma once

namespace rcj {

// RCJ サッカー Infrared（旧 Lightweight）のフィールド。
// 出典: https://robocup-junior.github.io/soccer-rules/master/field_specification.html（2026-06-03 版）
struct FieldSpec {
    double total_len = 2.43;   // 壁から壁（長辺）
    double total_wid = 1.82;   // 壁から壁（短辺）
    double line_len = 2.19;    // 白線の長方形（長辺）。白線の外側のふちまで。ふちから壁までが 12cm
    double line_wid = 1.58;    // 白線の長方形（短辺）
    double line_thick = 0.02;  // 白線の太さ
    double goal_w = 0.60;      // ゴールの内幅
    double goal_d = 0.074;     // ゴールの奥行き
    double pen_depth = 0.25;   // ペナルティエリアの奥行き
    double pen_width = 0.80;   // ペナルティエリアの幅
    double pen_corner_r = 0.15;       // ペナルティエリア前側の角の丸み
    double neutral_from_end = 0.45;   // 中立点: 短辺の白線からの距離。横位置はペナルティエリアの側線と同じ
    double center_circle_d = 0.60;    // センターサークル（細い黒線。ラインセンサーは反応しない）
    double wedge_base = 0.10;         // 壁際の傾斜の幅。ボールを内側へ転がし戻す（ゴールの中には無い）
    double wedge_rise = 0.02;         // 傾斜の高さ

    double neutralX() const { return line_len / 2 - neutral_from_end; }
    double neutralY() const { return pen_width / 2; }
};

struct Params {
    // ロボット
    double robot_radius = 0.1095;    // 直径 21.9cm（ルールの上限 22cm から 1mm あけた、ふつうの機体）
    double robot_mass = 1.4;         // 仮。ルールの上限は 1.5kg
    // ぶつかったときに重さの差が効く割合（仮。1 = 重さどおり、0 = 重さを見ない）。ロボットはモーターで車輪を回し続けて
    // 押し返すので、押し合いの強さは重さよりモーターのトルクで決まる。重さの差はこの割合だけ効かせる
    double mass_effect = 0.01;
    double max_wheel_speed = 1.9;    // モーター値 255 のときの車輪の速さ（AIR 実機の理論値。2026-10-12 に開発者から）。
                                     // 機体ごとに変えるときは Robot::max_wheel_speed を使う
    double wheel_dist = 0.09;        // 中心から車輪までの距離（仮）
    double motor_tau = 0.08;         // 指令に追いつくまでの遅れの時定数（仮）
    double max_accel = 4.0;          // 加速度の上限 [m/s²]（仮。約 0.4G。オムニの車輪で出せる現実的な値）。機体ごとに変えるときは Robot::max_accel を使う
    // 床のグリップ（車輪と床の摩擦係数 μ）。車輪が床を押せる力は μ × 重さ × 重力 まで。それより急に速さや向きを
    // 変えようとすると車輪が滑り、滑っている間は slip_ratio 倍しか押せない（滑り出すと止まりにくい）。0 = 滑らない
    double grip = 0.0;
    double slip_ratio = 0.7;
    // 正面のかき込み口（ロボットの外周を正面で切り取ったくぼみ）。幅か深さが 0 なら、くぼみの無い丸
    double pocket_width = 0.0;       // 口の幅 [m]
    double pocket_depth = 0.0;       // 口の深さ [m]（外周から奥の壁まで）

    // ボール
    double ball_radius = 0.021;      // 直径 42mm（2026 年からの新しい IR ボール）
    double ball_mass = 0.046;        // ゴルフボール相当
    double ball_friction = 1.5;      // 転がりで減速する加速度 [m/s²]（開発者の指定）
    double ball_wall_restitution = 0.5;   // 壁での跳ね返り（仮）
    double ball_robot_restitution = 0.2;  // ロボットでの跳ね返り（仮）
    double robot_contact_friction = 0.2;  // ロボット同士がこすれるときの摩擦係数（仮）。押し合う強さに比例して、横にずれる速さを減らす

    // キッカーと保持判定
    double kick_speed = 1.6;         // キック直後のボールの速さ [m/s]（同上）。機体ごとに変えるときは Robot::kick_speed
    double kick_cooldown = 1.05;     // 次に蹴れるまでの時間（AIR 実機の充電シーケンスに合わせた）
    double catch_angle_deg = 20.0;   // 正面 ±この角度にあれば保持とみなす
    double catch_gap = 0.012;        // ロボットとボールのすき間がこれ未満なら保持

    // 自動審判の入・切。切っても World::sendOff() などを呼べば手動で判定できる
    bool auto_lack_of_progress = true;  // ボールが動かないとき中立点へ戻す
    bool goal_kickoff = true;           // ゴールに入ったら自動で得点を数えてキックオフに戻す
    bool goal_recenter = false;         // goal_kickoff が false のとき: true ならボールだけ中央へ戻す、
                                        // false なら何もしない（得点は World::awardGoal() で人が決める）
    double goal_restart_wait = 3.0;     // 得点のあと、キックオフの位置で止めておく時間 [s]（画面に 3・2・1 と出す）

    // 審判: ボールがこの時間ほとんど動かなければ、近くの中立点へ戻す
    double no_progress_time = 4.0;
    double kickoff_ball_jitter = 0.05;  // キックオフでボールを上下にずらす最大の幅 [m]（毎回同じ展開にならないように。0 = 真ん中）
    double no_progress_dist = 0.10;

    // 場外（ルール 2.8）: 壁に触れるか、ペナルティエリアに完全に入ると退場
    bool out_of_bounds_rule = true;  // 自動で退場にするか
    double out_penalty_time = 60.0;  // 退場の長さ
    double brain_delay = 0;          // 処理の遅れ [s]: 頭脳が出した指令が、この時間たってからモーターなどに届く
    double auto_return_time = 0;     // 白線の外にこの時間いたら、内側の一番近い所へ戻す（練習モード用。0 = 戻さない）
    double pushed_out_gap = 0.03;    // 相手ロボットとのすき間がこれ未満なら「押し出された」とみなして退場にしない（仮）

    // ペナルティエリアの中の判定（ルール 2.6）
    bool pushing_rule = true;           // プッシングを自動で取るか
    bool multiple_defense_rule = true;  // マルチプルディフェンスを自動で取るか
    double touch_gap = 0.005;           // すき間がこれ未満なら「触れている」とみなす
    // 審判が判定するまでの時間（仮。ルールでは「審判の裁量」なので、一瞬触れただけでは取らないようにしている）
    double pushing_call_time = 1.0;           // プッシングの状態がこの時間続いたら取る
    double multiple_defense_call_time = 0.3;  // 2 台がエリアに入った状態がこの時間続いたら取る
    double pushing_goal_time = 0.1;     // プッシングの状態がこの時間続いたあと、
    double pushing_goal_window = 0.5;   // この時間以内に入ったゴールは認めない（仮）

    // 行動ログ: センサーや状態がこの時間続けて変わったままなら「変わった」と記録する（一瞬のちらつきは記録しない）
    double log_settle_time = 0.1;

    // ドリブラー（仮の簡易モデル）: 回している間、捕球部にあるボールを正面の定位置へ引き寄せる
    double dribble_reach = 0.03;     // ロボットとボールのすき間がこれ未満なら効く
    double dribble_pull = 25.0;      // 引き寄せの強さ [1/秒]
    double dribble_kick_lock = 0.3;  // 蹴ったあと、この時間はボールを引き寄せない

    // カメラ（仮）。視野角は左右あわせた角度
    double front_cam_fov_deg = 60.0;  // 前カメラ（アタッカー機）。実機プログラムの HFOV = 60 に合わせた
    double back_cam_fov_deg = 100.0;  // 後ろカメラ。実機プログラムの角度の計算（1 度 = 2.5 画素）から逆算した
    double cam_ball_range = 0.80;     // 前カメラにボールが映る距離
    double back_cam_center_deg = 170.0;  // 後ろカメラの向き。実機プログラムの角度の計算（+180 - 10）から、真後ろから 10 度ずれている
    // ゴールまでの距離も送る全方位カメラ（AIR_omnicam_goal.py）で、送る距離の値が 200 になる本当の距離 [m]（仮）。
    // スクリプトは「cm」として送るが、校正表が仮の値のままで、実際の距離より大きな値になっている。距離は値に比例するとしている
    double omni_dist200_m = 0.40;

    // センサー
    int line_sensor_count = 32;      // リング状ラインセンサーの個数（AIR 世界大会機と同じ）
    double line_ring_radius = 0.085; // リングの半径（仮）
    double ir_k = 15.0;              // ボールの強さ = ir_k / 距離[m]（仮。0.3m で 50）
    double ir_angle_sigma_deg = 2.0; // ボール角度のばらつき（仮）
    double ir_strength_sigma = 1.0;  // ボール強さのばらつき（仮）
    double compass_sigma_deg = 0.0;  // コンパスのばらつき
};

}  // namespace rcj
