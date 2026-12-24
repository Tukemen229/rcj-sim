// フィールド・ボール・ロボットをまとめた「世界」。step() で時間を 1 コマ進める。
//
// 座標の約束: フィールド中央が原点、x は長辺方向、y は短辺方向（上から見て左が +y）。
// チーム 0 は +x のゴールを攻める。チーム 1 は -x のゴールを攻める。
#pragma once
#include <deque>
#include <memory>
#include <random>
#include <string>
#include <vector>

#include "controller.h"
#include "params.h"
#include "vec2.h"

namespace rcj {

struct Ball {
    Vec2 pos, vel;
};

// カメラから見たゴールの見えている区間 [度]
struct GoalSpan {
    double lo, hi;
};

// ロボットの形。addRobot() のときに Params の値で埋まり、チームの設定ファイルで台ごとに変えられる
struct RobotShape {
    double radius = 0.1095;     // 半径 [m]（直径 21.9cm。ルールの上限 22cm から 1mm あけた）
    double mass = 1.4;          // 重さ [kg]
    double wheel_dist = 0.09;   // 中心から車輪までの距離 [m]
    std::vector<double> wheel_angle_deg{45, 135, 225, 315};  // 車輪の位置の角度（正面 0・時計回り）。2〜8 個
    int line_count = 32;        // リング状ラインセンサーの個数（0〜64）
    double line_ring_radius = 0.085;  // リングの半径 [m]
    double pocket_width = 0;    // 正面のかき込み口の幅 [m]（0 = 口なし）
    double pocket_depth = 0;    // かき込み口の深さ [m]（外周から奥の壁まで）
    double grip = 0;            // 床のグリップ（摩擦係数 μ）。0 = 滑らない
    bool hasPocket() const { return pocket_width > 0 && pocket_depth > 0; }
    // ロボットの向きで見た位置（前, 右）[m] から、ロボットの外側までの距離（中ならマイナス）
    double distance(double front, double right) const;
    double ballSeat(double ball_radius) const;  // 正面に触れているボールの中心までの距離（口があれば口の奥）
};

struct Robot {
    int team = 0;
    std::string label;
    Vec2 pos, vel;
    double theta = 0;   // 正面の向き [rad]。x 軸から反時計回り
    double theta0 = 0;  // 起動時の向き（コンパスの 0 度）
    double omega = 0;   // 回転の速さ [rad/s]。反時計回りがプラス
    Command cmd;
    RobotShape shape;
    double max_wheel_speed = 0;  // この機体だけの最高速 [m/s]。0 以下なら Params の値を使う
    double max_accel = 0;        // この機体だけの加速度の上限 [m/s²]。0 以下なら Params の値を使う
    double max_brake = 0;        // この機体だけのブレーキ（いまの動きに逆らう向きの加速度）の上限 [m/s²]。0 以下なら加速度の上限と同じ
    double kick_speed = 0;       // この機体だけのキックの速さ [m/s]。0 以下なら Params の値を使う
    double delay = -1;           // この機体だけの処理の遅れ [s]。0 より小さければ Params の値を使う
    double front_cam_fov = 0;    // この機体だけの前カメラの視野角 [度]。0 以下なら Params の値を使う
    double back_cam_fov = 0;     // この機体だけの後ろカメラの視野角 [度]。0 以下なら Params の値を使う
    double frontFov(const Params& p) const;  // 使う視野角（この機体の値か Params の値）
    double backFov(const Params& p) const;
    double dribble_accel = 0;    // ドリブラーがボールを引き留める力の上限（ボールの加速度 [m/s²]）。0 以下なら上限なし（ほぼ離さない）
    double cam_delay = 0;        // カメラの遅れ [s]: カメラに映ったもの（ゴールとボール）が、この時間たってから頭脳に届く
    std::deque<SensorData> cam_frames;  // 遅れて届くカメラの様子（撮った時刻は time_ms）
    std::deque<std::pair<double, Command>> delayed;  // 遅れて届く指令（届く時刻と指令）
    double kick_timer = 0;  // 0 以下なら蹴れる
    double dribble_lock = 0;  // 蹴った直後はドリブラーが効かない（残り時間）
    double penalty_left = 0;  // 退場の残り時間。0 より大きいあいだはフィールドにいない
    int penalties = 0;        // 退場になった回数
    const char* out_reason = "";  // 直近の退場の理由（"wall" / "penalty area" / "manual"）
    // 右の欄のスイッチで「無効」にした機体。退場と同じくフィールドにいないが、時間がたっても戻らない
    bool disabled = false;
    bool onField() const { return penalty_left <= 0 && !disabled; }
    // 人が持ち上げている間は true。フィールドの上にはいるが、ボールにもほかのロボットにも触れず、
    // 自分では動かず、場外の判定も受けない（置いた時点から普通に戻る）
    bool held = false;
    bool active() const { return onField() && !held; }
    // 相手に押されて場外の状態になっている（pushed out）。押されなくなった時点で、審判がフィールドへ少し戻す
    bool pushed_out = false;
    double outside_time = 0;  // 中心が白線の外に出ている時間（Params::auto_return_time で中へ戻すのに使う）
    bool slipping = false;  // 車輪が床の上で滑っている（RobotShape::grip を超えて速さや向きを変えようとした）
    SensorData last_sensor;
    std::unique_ptr<Controller> ctrl;

    // 行動ログ用: 前のコマまでの様子（World::trackRobot が使う）
    struct Track {
        bool started = false;
        bool stable[4] = {};    // 落ち着いた値（保持 / ボールが見える / ライン反応 / ドリブラー）
        double since[4] = {};   // 落ち着いた値と違う状態が続いている時間
        int state = -1;         // 落ち着いた状態番号
        int state_cand = -1;    // 変わりかけの状態番号
        double state_since = 0;
    } track;
};

// ロボットの行動 1 件ぶんの記録
struct RobotEvent {
    enum Kind { Kick, KickMiss, Catch, Release, BallFound, BallLost, LineOn, LineOff, DribbleOn, DribbleOff, State };
    double time = 0;
    Kind kind = Kick;
    int team = 0;
    std::string label;
    int from = -1, to = -1;  // State のとき: 変わる前と後の状態番号
    std::string brain;       // 頭脳の名前（状態番号に名前を付けるのに使う）
};

// 審判の判定 1 件ぶんの記録
struct RefEvent {
    enum Kind { Kickoff, Goal, LackOfProgress, OutOfBounds, Return, Pushing, PushingNoGoal, MultipleDefense, PushedOut };
    double time = 0;
    Kind kind = Kickoff;
    int team = -1;            // 関係するチーム（得点したチーム、またはロボットのチーム）。無ければ -1
    std::string label;        // 関係するロボットの名前。無ければ空
    std::string reason;       // 場外の理由（"wall" / "penalty area" / "manual"）
    int score[2] = {0, 0};    // その時点の得点
};

class World {
public:
    explicit World(unsigned seed = 1);

    FieldSpec field;
    Params p;
    Ball ball;
    std::vector<Robot> robots;
    double time = 0;
    int score[2] = {0, 0};
    int ball_resets = 0;         // 審判がボールを中立点へ戻した回数
    int pushing_calls = 0;           // プッシングを取った回数
    int multiple_defense_calls = 0;  // マルチプルディフェンスを取った回数
    const char* last_call = "";      // 直近の自動判定（"pushing" / "pushing (no goal)" / "multiple defense" / "pushed out"）
    double last_call_time = -1e9;    // その時刻
    std::vector<RefEvent> ref_log;   // 審判の判定の記録（古い順）。手動の判定も入る
    std::vector<RobotEvent> robot_log;  // ロボットの行動の記録（古い順）。多くなったら古いぶんから捨てる
    bool ball_fixed = false;     // ボールをその場に固定する（練習用。押しても蹴っても動かない）
    // 摩擦なしモード: ball_free の間はボールが減速しない。ロボットに触れた時点で ball_free が切れて普通に戻る。
    // ball_free を入れ直すのは画面側（ボールを置いた・投げたとき）
    bool ball_frictionless = false;
    bool ball_free = false;

    std::vector<Segment> walls;  // ぶつかる壁（外周とゴールの箱）
    std::vector<Segment> lines;  // 白線（ラインセンサーが反応する）

    // 形は Params の値になる（あとで Robot::shape を変えてもよい）
    Robot& addRobot(int team, Vec2 pos, std::unique_ptr<Controller> ctrl, const std::string& label);
    RobotShape defaultShape() const;  // Params の値でできた形
    void setHome(size_t index, Vec2 pos) { home_.at(index) = pos; }  // キックオフで戻る位置を変える
    void kickoff();              // 全員を初期位置に戻してボールを中央へ
    void kickoff(int team);      // team（0 = 青, 1 = 黄）のキックオフ: 相手チームの機体はセンターサークルの外に置く（-1 なら中立）
    void placeBall(Vec2 at);     // 手でボールを置く（壁の外を指したら、壁の内側の一番近い所に置く）。止めておく
    void refreshSensors();
    void delayCamera(Robot& r) const;  // last_sensor のカメラの値を、cam_delay だけ前のものに差し替える       // 表示用の白線の反応（last_sensor.line）を今の位置で測り直す（乱数は使わない。止めて手で動かしたとき用）

    // 審判の判定。自動審判が使うほか、画面のボタンから手動でも呼べる
    void sendOff(Robot& r, const char* reason);  // 退場（1 分）
    void returnRobot(Robot& r);                  // 復帰: ボールから一番遠い空いた中立点へ、自ゴール向き
    // 右の欄のスイッチ: 無効ならフィールドから外し、有効に戻すと入れる（試合は続く）。
    // 入れる場所は、atHome なら キックオフの位置、そうでなければ ボールから一番遠い空いた中立点
    void setEnabled(Robot& r, bool on, bool atHome = false);
    Vec2 kickoffSpot(size_t i, int kicker) const;  // i 番目のロボットのキックオフの位置（kicker = キックオフするチーム、-1 = 中立）
    void pushBack(Robot& r);                     // pushed out: 場外の状態から、フィールドへ少しだけ戻す
    void placeBallNeutral();                     // 進展なし: ボールを一番近い空いた中立点へ
    void awardGoal(int team);                    // team に 1 点入れてキックオフに戻す（goal_restart_wait の間は止めておく）
    double restartLeft() const { return restart_left_; }     // 得点のあと、動き出すまでの残り時間 [s]（0 なら動いている）
    void callPushing(const char* call = "pushing");  // プッシング: ボールを一番遠い空いた中立点へ
    void callMultipleDefense(Robot& r);          // マルチプルディフェンス: r を一番遠い空いた中立点へ
    void step(double dt);        // センサー → 頭脳 → 物理 の順に 1 コマ進める
    SensorData sense(const Robot& r);
    bool isCaught(const Robot& r) const;
    bool onLine(Vec2 point) const;
    bool touchingWall(const Robot& r) const;         // 外周の壁に触れているか
    bool fullyInPenaltyArea(const Robot& r) const;   // ペナルティエリアに完全に入っているか
    bool outsideLines(const Robot& r) const;         // 中心が白線の外に出ているか
    void bringInside(Robot& r);                      // 白線の内側の一番近い所へ戻す（機体がまるごと線の内側に入る位置）
    bool partlyInPenaltyArea(const Robot& r) const;  // ペナルティエリアに一部でも入っているか
    double penaltyAreaDist(Vec2 pos) const;          // ペナルティエリアのふちまでの距離（中ならマイナス）
    bool pushingNow() const;                         // いまプッシングの条件がそろっているか
    std::vector<Vec2> neutralSpots() const;          // 中央 + 四隅寄りの 4 か所
    bool spotFree(Vec2 spot) const;                  // その場所にロボットがいないか
    Vec2 lineSensorPos(const Robot& r, int i) const;
    // カメラに映るゴールの範囲。ownGoal = 自ゴールを見るか、center = カメラの向き（正面 0・時計回りの度）、
    // fov = 視野角。ゴールの口のうち、視野に入り、ほかのロボットの陰になっていない部分を、
    // カメラの向きを 0 とした角度の区間（左端 lo < 右端 hi）の並びで返す。見えなければ空
    std::vector<GoalSpan> goalView(const Robot& r, bool ownGoal, double center, double fov) const;

private:
    void buildField();
    void driveRobot(Robot& r, double dt);
    void collide();
    double collisionMass(const RobotShape& sh) const;  // ぶつかったときに使う重さ
    void ballVsRobot(Robot& r);
    void referee(double dt);
    void outOfBounds(double dt);
    void logEvent(RefEvent::Kind kind, const Robot* r = nullptr, int team = -1);
    void resetToKickoff(int kicker = -1);  // kicker = キックオフするチーム（-1 = 中立）
    void logRobot(const Robot& r, RobotEvent::Kind kind, int from = -1, int to = -1);
    void trackRobot(Robot& r, double dt);
    void insidePenaltyArea(double dt);
    bool furthestFreeSpot(Vec2& spot) const;  // ボールから一番遠い空いた中立点。無ければ false
    double pushing_timer_ = 0;       // プッシングの条件が続いている時間
    double pushing_seen_time_ = -1e9;  // プッシングの状態を最後に見た時刻
    double multi_timer_[2][2] = {};  // [チーム][どちらのエリアか] に 2 台入っている時間
    Vec2 progress_pos_;          // 「進展なし」を数え始めたときのボール位置
    double progress_timer_ = 0;
    std::vector<Vec2> home_;  // addRobot したときの位置
    double restart_left_ = 0;  // 得点のあと、動き出すまでの残り時間
    bool reverse_order_ = false;  // ボールを扱う順番を、この 1 コマは逆にする
    // 後から計算した機体がボールの速度を上書きするので、順番を 1 コマごとに入れ替えて、取り合いを公平にする
    Robot& inTurn(size_t i) { return robots[reverse_order_ ? robots.size() - 1 - i : i]; }
    std::mt19937 rng_;
};

}  // namespace rcj
