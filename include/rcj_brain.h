/*
 * rcj-sim に自分のチームの頭脳（ロボットのプログラム）を差し込むための約束。
 * C でも C++ でも使える。このファイルだけを自分のプログラムに include すればよい。
 *
 * 頭脳は共有ライブラリ（Mac は .dylib、Linux は .so、Windows は .dll）にして、次の 2 つの関数を公開する。
 *   RCJ_EXPORT void rcj_setup(const RcjRobotInfo* info);         ロボットを置いたときに 1 回
 *   RCJ_EXPORT void rcj_loop(const RcjSensors* in, RcjCommand* out);  シミュレーションの 1 コマごと
 * 名前を付けたいときは、次の関数も公開する（無ければファイル名が名前になる）。
 *   RCJ_EXPORT const char* rcj_name(void);
 *
 * 共有ライブラリはロボット 1 台ごとに別々に読み込まれるので、グローバル変数を使ってもほかの台とは混ざらない
 * （Arduino の setup() / loop() と同じ書き方でよい）。
 *
 * 角度の約束: ロボットの正面が 0 度、時計回りがプラス（右 = 90、後ろ = 180、左 = 270）。
 * 距離は m、時間は ms。
 *
 * 構造体に項目を足すときは末尾に足し、RCJ_BRAIN_API の番号を上げる（前に作った頭脳もそのまま読めるように）。
 */
#ifndef RCJ_BRAIN_H
#define RCJ_BRAIN_H

#define RCJ_BRAIN_API 1
#define RCJ_MAX_WHEELS 8
#define RCJ_MAX_LINE 64

#if defined(_WIN32)
#define RCJ_EXPORT_ATTR __declspec(dllexport)
#else
#define RCJ_EXPORT_ATTR __attribute__((visibility("default")))
#endif
#ifdef __cplusplus
#define RCJ_EXPORT extern "C" RCJ_EXPORT_ATTR
extern "C" {
#else
#define RCJ_EXPORT RCJ_EXPORT_ATTR
#endif

enum { RCJ_ROLE_ATTACKER = 0, RCJ_ROLE_DEFENDER = 1 };

/* ロボットを置いたときに渡す情報（試合のあいだ変わらない） */
typedef struct RcjRobotInfo {
    int api;            /* シミュレーターの RCJ_BRAIN_API */
    int own_goal_blue;  /* 自ゴールが青なら 1、黄なら 0 */
    int role;           /* RCJ_ROLE_ATTACKER か RCJ_ROLE_DEFENDER（画面で選んだ役割） */
    double robot_radius;  /* ロボットの半径 [m] */

    /* 車輪: i 番の車輪の位置の角度。RcjCommand の motor[i] がこの車輪になる */
    int wheel_count;
    double wheel_angle_deg[RCJ_MAX_WHEELS];

    /* リング状ラインセンサー: i 番のセンサーの位置の角度 */
    int line_count;
    double line_angle_deg[RCJ_MAX_LINE];
} RcjRobotInfo;

/* センサーの値（1 コマごと） */
typedef struct RcjSensors {
    double time_ms;     /* 試合開始からの時間（Arduino の millis() に相当） */

    /* IR ボールセンサー */
    int ball_found;     /* 見えていれば 1 */
    int ball_angle;     /* 0〜359。見えないときは 999 */
    int ball_strength;  /* 0〜255。近いほど大きい */

    double heading_deg; /* コンパス: 起動時の向きを 0 として -180〜180、時計回りがプラス */

    unsigned char line[RCJ_MAX_LINE];  /* ラインセンサー。白線の上なら 1（個数は RcjRobotInfo の line_count） */

    int ball_caught;    /* 正面の保持センサーがボールを捉えている */
    int kick_ready;     /* キッカーの充電が済んでいる */

    /* 全方位カメラ: ゴールの方向（0〜360）と、ゴールの口の真ん中までの距離 [m] */
    double own_goal_angle, own_goal_dist;
    double opp_goal_angle, opp_goal_dist;

    /* 前カメラに映ったボール（正面の近くだけ見える） */
    int cam_ball_seen;
    double cam_ball_angle;  /* 正面 0、右がプラス */
    double cam_ball_dist;   /* [m] */

    /* カメラに映ったゴール（視野の外や、ほかのロボットの陰になった部分は映らない） */
    int front_goal_seen;          /* 前カメラ: 相手ゴール */
    double front_goal_angle;      /* 映った部分の真ん中（正面 0、右がプラス、-180〜180） */
    double front_goal_width_deg;  /* 映った部分の幅 [度] */
    int back_goal_seen;           /* 後ろカメラ: 自ゴール */
    double back_goal_angle;       /* 映った部分の真ん中（0〜360） */
} RcjSensors;

/* 頭脳からの指令（rcj_loop を呼ぶ前に、state は -1、ほかは 0 にしてある） */
typedef struct RcjCommand {
    /* モーター値 -255〜255。プラスで、ロボットを時計回り（上から見て）に回す向きに地面を蹴る。
     * 全部の車輪をプラスにすると、その場で右に旋回する */
    double motor[RCJ_MAX_WHEELS];
    int kick;     /* 1 にしたコマでキッカーを作動させる（充電中なら何も起きない） */
    int dribble;  /* 1 のあいだドリブラーを回す */
    int state;    /* 画面に出す状態の番号（自由に使ってよい。使わなければ -1 のままでよい） */
} RcjCommand;

#ifdef __cplusplus
}
#endif
#endif
