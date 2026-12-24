// シミュレーターの基本動作の確認。約束した向き・符号どおりに動くかを確かめる。
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <exception>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <string>
#include <vector>

#include "app/number_input.h"
#include "app/playback.h"
#include "app/history.h"
#include "app/robot_slots.h"
#include "app/popup.h"
#include "controllers/self_update.h"
#include "app/scenario.h"
#include "app/ui_scale.h"
#include "controllers/air_loader.h"
#include "controllers/drive.h"
#include "controllers/process.h"

using namespace rcj;

static int failures = 0;
// RCJ_TEST_TRACE を付けて動かすと、確かめた行を 1 つずつ書き出す（途中で落ちたとき、どこまで進んだか分かるように）
static const bool kTrace = std::getenv("RCJ_TEST_TRACE") != nullptr;
#define CHECK(cond)                                                        \
    do {                                                                   \
        if (kTrace) std::printf("check %d\n", __LINE__);                  \
        if (!(cond)) {                                                     \
            std::printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond);    \
            failures++;                                                    \
        }                                                                  \
    } while (0)

// テストで作ったファイルやフォルダを消す。消せなくても（Windows で git の読み取り専用のファイルが残るなど）止まらない
static void removeQuietly(const std::filesystem::path& p) {
    std::error_code ec;
    std::filesystem::remove_all(p, ec);
}

static const double kDt = 0.001;

static void run(World& w, double seconds) {
    int n = (int)std::lround(seconds / kDt);
    for (int i = 0; i < n; i++) w.step(kDt);
}

// 決まった指令を出し続けるロボット 1 台だけの世界
static World single(int team, Vec2 pos, Command cmd) {
    World w;
    w.ball.pos = {0.0, 0.8};  // 邪魔にならない場所
    w.addRobot(team, pos, std::make_unique<FnController>([cmd](const SensorData&) { return cmd; }), "T");
    return w;
}

int main() {
    std::setvbuf(stdout, nullptr, _IONBF, 0);  // 落ちても、そこまでの出力が残るように
    std::set_terminate([] {                    // 予期しない例外で止まったら、その中身を書く
        try {
            if (auto e = std::current_exception()) std::rethrow_exception(e);
        } catch (const std::exception& e) {
            std::printf("uncaught exception: %s\n", e.what());
        } catch (...) {
            std::printf("uncaught exception\n");
        }
        std::abort();
    });
    {   // 0 度 = 前進。チーム 0 は +x を向いている
        World w = single(0, {-0.5, 0}, omniDrive(0, 128, 0));
        run(w, 0.5);
        CHECK(w.robots[0].pos.x > -0.5 + 0.3);
        CHECK(std::fabs(w.robots[0].pos.y) < 0.01);
        CHECK(std::fabs(w.robots[0].last_sensor.heading_deg) < 1.0);
        // 速さは 128/255 * 最高速 に落ち着く
        CHECK(std::fabs(w.robots[0].vel.len() - 128.0 / 255.0 * w.p.max_wheel_speed) < 0.05);
    }
    {   // 90 度 = 右。+x を向いているときの右は -y
        World w = single(0, {0, 0}, omniDrive(90, 128, 0));
        run(w, 0.3);
        CHECK(w.robots[0].pos.y < -0.15);
        CHECK(std::fabs(w.robots[0].pos.x) < 0.01);
    }
    {   // チーム 1 は逆を向いているので、前進で -x へ進む
        World w = single(1, {0.5, 0}, omniDrive(0, 128, 0));
        run(w, 0.3);
        CHECK(w.robots[0].pos.x < 0.5 - 0.15);
    }
    {   // 旋回がプラスなら時計回り = コンパスの値が増える
        World w = single(0, {0, 0}, omniDrive(0, 0, 30));
        run(w, 0.1);
        CHECK(w.robots[0].last_sensor.heading_deg > 5);
        CHECK(w.robots[0].pos.len() < 0.01);
    }
    {   // 向きがずれても headingHold で 0 度へ戻る
        World w;
        w.ball.pos = {0, 0.8};
        w.addRobot(0, {0, 0}, std::make_unique<FnController>([](const SensorData& s) {
            return omniDrive(0, 0, headingHold(s));
        }), "T");
        w.robots[0].theta = deg2rad(-70);  // 時計回りに 70 度ずれた状態
        run(w, 1.5);
        CHECK(std::fabs(w.robots[0].last_sensor.heading_deg) < 2.0);
    }
    {   // ボールセンサー: 左前 45 度にあるボールは 315 度に見える。近いほど強い
        World w = single(0, {0, 0}, Command{});
        w.p.ir_angle_sigma_deg = 0;
        w.p.ir_strength_sigma = 0;
        w.ball.pos = {0.3, 0.3};
        SensorData far = w.sense(w.robots[0]);
        CHECK(far.ball_found && far.ball_angle == 315);
        w.ball.pos = {0.15, 0.15};
        SensorData near = w.sense(w.robots[0]);
        CHECK(near.ball_strength > far.ball_strength);
        // 真後ろは 180 度
        w.ball.pos = {-0.4, 0};
        CHECK(w.sense(w.robots[0]).ball_angle == 180);
    }
    {   // ほかのロボットの陰に入ったボールは見えない
        World w = single(0, {0, 0}, Command{});
        w.addRobot(1, {0.3, 0}, nullptr, "X");
        w.ball.pos = {0.6, 0};
        CHECK(!w.sense(w.robots[0]).ball_found);
        CHECK(w.sense(w.robots[0]).ball_angle == 999);
    }
    {   // ラインセンサー: 中央では反応なし。右のタッチラインの真上では前(0番)と後ろ(16番)が反応
        World w = single(0, {0, 0}, Command{});
        SensorData s = w.sense(w.robots[0]);
        int on = 0;
        for (bool b : s.line) on += b;
        CHECK(on == 0);
        w.robots[0].pos = {0, -(w.field.line_wid - w.field.line_thick) / 2};
        s = w.sense(w.robots[0]);
        CHECK(s.line[0] && s.line[16]);
        CHECK(!s.line[8] && !s.line[24]);
    }
    {   // 白線の位置: 219×158cm は白線の外側のふちまで。ふちから壁までが 12cm（ルールのフィールド仕様書 1 と A.3.5）
        World w;
        const double wx = w.field.total_len / 2, wy = w.field.total_wid / 2;  // 壁
        for (double sgn : {-1.0, 1.0}) {
            CHECK(!w.onLine({sgn * (wx - 0.119), 0.6}) && !w.onLine({0.3, sgn * (wy - 0.119)}));  // ふちの 1mm 外
            CHECK(w.onLine({sgn * (wx - 0.121), 0.6}) && w.onLine({0.3, sgn * (wy - 0.121)}));    // ふちの 1mm 内
            CHECK(w.onLine({sgn * (wx - 0.139), 0.6}) && w.onLine({0.3, sgn * (wy - 0.139)}));    // 太さ 2cm の内側のふち
            CHECK(!w.onLine({sgn * (wx - 0.141), 0.6}) && !w.onLine({0.3, sgn * (wy - 0.141)}));
            CHECK(!w.onLine({sgn * (wx - 0.119), w.field.pen_width / 2}));  // ペナルティエリアの線も、ふちからはみ出さない
        }
    }
    {   // ペナルティエリア: 前の線の中央は白線、丸めた角の外側（四角なら角になる位置）は白線ではない
        World w;
        double lx = w.field.line_len / 2;
        CHECK(w.onLine({lx - w.field.pen_depth, 0.0}));
        CHECK(!w.onLine({lx - w.field.pen_depth, w.field.pen_width / 2}));
        CHECK(w.onLine({-(lx - 0.05), -w.field.pen_width / 2}));
        // 角の円弧の途中（45 度の位置）
        double r = w.field.pen_corner_r, c = r * std::sqrt(0.5);
        CHECK(w.onLine({lx - w.field.pen_depth + r - c, w.field.pen_width / 2 - r + c}));
    }
    {   // 壁際の傾斜: 壁のそばに置いたボールは内側へ転がり出す
        World w = single(0, {-0.8, -0.6}, Command{});
        w.p.ball_friction = 0.5;
        w.ball.pos = {0.3, 0.85};
        run(w, 1.0);
        CHECK(w.ball.pos.y < 0.85 - 0.03);
    }
    {   // ゴールの方向: 中央にいれば相手ゴールは正面、自ゴールは真後ろ
        World w = single(0, {0, 0}, Command{});
        SensorData s = w.sense(w.robots[0]);
        CHECK(std::fabs(wrap180(s.opp_goal_angle)) < 0.01);
        CHECK(std::fabs(s.own_goal_angle - 180) < 0.01);
        CHECK(std::fabs(s.opp_goal_dist - w.field.line_len / 2) < 1e-9);
    }
    {   // 保持してキックするとボールが前へ飛び、ゴールに入って得点になる
        Command kick;
        kick.kick = true;
        World w = single(0, {0.5, 0}, kick);
        w.p.kick_speed = 3.0;  // 既定値に左右されないよう、この確認用の値を決めておく
        w.p.ball_friction = 0.5;
        w.ball.pos = {0.5 + w.p.robot_radius + w.p.ball_radius + 0.002, 0};
        CHECK(w.isCaught(w.robots[0]));
        run(w, 0.01);
        CHECK(w.ball.vel.x > 2.0);
        run(w, 1.0);
        CHECK(w.score[0] == 1 && w.score[1] == 0);
    }
    {   // 壁: 斜めに速く打ったボールもフィールドの外へ出ない
        World w = single(0, {-0.8, -0.6}, Command{});
        w.p.ball_friction = 0.5;
        w.ball.pos = {0, 0.3};
        w.ball.vel = {4.0, 3.1};
        bool inside = true;
        for (int i = 0; i < 5000; i++) {
            w.step(kDt);
            if (std::fabs(w.ball.pos.x) > w.field.total_len / 2 || std::fabs(w.ball.pos.y) > w.field.total_wid / 2) inside = false;
        }
        CHECK(inside);
        CHECK(w.ball.vel.len() < 4.0);  // 摩擦と跳ね返りで遅くなっている
    }
    {   // 数字の打ち込み: 半角も全角（日本語入力のまま）も受け付け、範囲の外は端に寄せる
        CHECK(numberChar('7') == '7' && numberChar('.') == '.' && numberChar('-') == '-');
        CHECK(numberChar(0xFF12) == '2' && numberChar(0xFF0E) == '.' && numberChar(0x3002) == '.' && numberChar(0xFF0D) == '-');
        CHECK(numberChar('a') == 0 && numberChar(0x3042) == 0);  // 英字や「あ」は入れない
        double v = 0;
        CHECK(parseNumber("21.9", 10, 25, v) && std::fabs(v - 21.9) < 1e-9);
        CHECK(parseNumber("40", 10, 25, v) && v == 25);
        CHECK(parseNumber("-3", 0, 5, v) && v == 0);
        CHECK(!parseNumber("", 0, 5, v) && !parseNumber(".", 0, 5, v) && !parseNumber("1.2.3", 0, 5, v));
    }
    {   // 画面の大きさの倍率は、窓が基準（1280×820）の何倍か。幅と高さの小さいほうに合わせ、5% きざみ、0.75 より小さくしない
        CHECK(std::fabs(ratioUiScale(1280, 820) - 1.0f) < 1e-6);
        CHECK(std::fabs(ratioUiScale(1920, 1230) - 1.5f) < 1e-6);
        CHECK(std::fabs(ratioUiScale(2560, 820) - 1.0f) < 1e-6);   // 横に長いだけなら大きくしない
        CHECK(std::fabs(ratioUiScale(1408, 902) - 1.1f) < 1e-6);   // 1.1 倍
        CHECK(std::fabs(ratioUiScale(1350, 900) - 1.05f) < 1e-6);  // 1.0547 → 1.05
        CHECK(std::fabs(ratioUiScale(800, 500) - 0.75f) < 1e-6);
    }
    {   // 浮かぶ使い方の囲み: 囲みの上のクリックは下のボタンに渡さない。外を押すと閉じる（そのクリックも渡さない）。
        // 「？」ボタンの上は、ボタンそのものが閉じるので何もしない。囲みが出ていなければ何もしない
        PopupClick in = popupClick(true, true, false);
        CHECK(in.eat && !in.close);
        PopupClick out = popupClick(true, false, false);
        CHECK(out.eat && out.close);
        PopupClick q = popupClick(true, false, true);
        CHECK(!q.eat && !q.close);
        PopupClick none = popupClick(false, false, false);
        CHECK(!none.eat && !none.close);
    }
    {   // 機体の一覧の「有効」: チームごとの台数と役割になる。最後の 1 台は無効にできない（試合はチームごと、練習は全体）
        const bool all[4] = {true, true, true, true};
        CHECK(teamPick(all, 0).count == 2 && teamPick(all, 1).count == 2);
        const bool onlyD0[4] = {false, true, true, false};
        CHECK(teamPick(onlyD0, 0).count == 1 && teamPick(onlyD0, 0).defenderFirst);
        CHECK(teamPick(onlyD0, 1).count == 1 && !teamPick(onlyD0, 1).defenderFirst);
        const bool none1[4] = {true, false, false, false};
        CHECK(teamPick(none1, 1).count == 0);
        CHECK(canToggle(all, 0, false));
        CHECK(!canToggle(onlyD0, 1, false));  // 試合: 青の最後の 1 台
        CHECK(canToggle(onlyD0, 1, true));    // 練習: 黄が残るのでよい
        CHECK(!canToggle(none1, 0, true));    // 練習: 全体の最後の 1 台
        CHECK(canToggle(none1, 3, true));     // 無効を有効にするのはいつでもよい
        // 画面に出す名前は BLUE1 など（見分け用の A0 などはそのまま）
        CHECK(std::string(displayName("A0")) == "BLUE1" && std::string(displayName("D0")) == "BLUE2");
        CHECK(std::string(displayName("A1")) == "YELLOW1" && std::string(displayName("D1")) == "YELLOW2");
        CHECK(std::string(displayName("X")) == "X");
    }
    {   // ロボット同士の接触には少し摩擦がある: 押し合いながら横へすべると、すべる速さが摩擦なしより減る
        auto slide = [](double mu) {
            World w(1);
            w.p.robot_contact_friction = mu;
            w.addRobot(0, {0, 0}, nullptr, "A0");
            w.addRobot(1, {0.21, 0}, nullptr, "A1");
            w.robots[0].vel = {0, 1.0};   // 横（y）へすべる
            w.robots[1].vel = {-1.0, 0};  // 横から押しつける
            w.step(0.001);
            return w.robots[0].vel.y;
        };
        const double none = slide(0.0), some = slide(0.3);
        CHECK(some < none - 0.05);
        CHECK(some > 0);                                 // 止まりきったり逆向きになったりはしない
        CHECK(Params().robot_contact_friction > 0);      // 既定でも少しある
    }
    {   // カメラの視野角は機体ごとに決められる: 正面から 35 度のボールは、視野 60 度（±30 度）では見えず、80 度なら見える
        World w(1);
        w.p.ir_angle_sigma_deg = 0;
        w.addRobot(0, {0, 0}, nullptr, "A0");
        Robot& r = w.robots[0];
        r.theta = 0;
        const double a = 35 * kPi / 180;
        w.ball.pos = {0.4 * std::cos(a), -0.4 * std::sin(a)};
        w.step(0.001);
        CHECK(!r.last_sensor.cam_ball_seen);
        r.front_cam_fov = 80;
        w.step(0.001);
        CHECK(r.last_sensor.cam_ball_seen && r.last_sensor.front_cam_fov_deg == 80);
        TeamBrain tb;
        tb.robot[0].front_cam_fov = 80;
        tb.robot[1].back_cam_fov = 150;
        World m(1);
        setupMatch(m, 2, 2, tb);
        CHECK(m.robots[0].front_cam_fov == 80 && m.robots[1].back_cam_fov == 150);  // 設定ファイルから機体へ
    }
    {   // コマ送りモード: → で 1 コマ（0.02 秒）、Shift+→ で 10 コマ進む。モードでないときの → では進まない
        CHECK(std::fabs(frameStepAdvance(true, true, false) - 0.02) < 1e-12);
        CHECK(std::fabs(frameStepAdvance(true, true, true) - 0.2) < 1e-12);
        CHECK(frameStepAdvance(true, false, false) == 0);
        CHECK(frameStepAdvance(false, true, false) == 0);
    }
    {   // 見るだけの巻き戻し: ← で前のコマを表示し、→ でいまへ戻る。いまにいるときの → は本当に進める合図（false）。
        // 覚えておくのは決めたコマ数まで（古いものから捨てる）。新しく覚えたら、いまの表示に戻る
        History h(5);
        for (int i = 0; i < 8; i++) {
            HistoryFrame f;
            f.time = i * 0.02;
            f.ball = {i * 0.1, 0};
            h.record(f);
        }
        CHECK(h.size() == 5 && !h.viewingPast());
        CHECK(h.shown() && std::fabs(h.shown()->time - 0.14) < 1e-9);
        h.stepBack();
        h.stepBack();
        CHECK(h.back() == 2 && h.viewingPast() && std::fabs(h.shown()->time - 0.10) < 1e-9);
        for (int i = 0; i < 10; i++) h.stepBack();
        CHECK(h.back() == 4 && std::fabs(h.shown()->time - 0.06) < 1e-9);  // いちばん古いところで止まる
        CHECK(h.stepForward() && h.back() == 3);
        h.toPresent();
        CHECK(!h.viewingPast() && !h.stepForward());
        h.stepBack();
        h.record(HistoryFrame{});
        CHECK(!h.viewingPast());
        h.clear();
        CHECK(h.size() == 0 && h.shown() == nullptr);
    }
    {   // 機体のスイッチを切り替えても試合は続く: 無効の機体はフィールドから外れ、時間がたっても戻らず、有効に戻すと入ってくる
        World w(7);
        const bool on[4] = {true, false, true, true};
        setupSlots(w, on, false);
        CHECK(w.robots.size() == 4 && w.robots[1].label == "D0");
        CHECK(!w.robots[1].onField() && w.robots[0].onField());
        w.awardGoal(0);
        for (int i = 0; i < 70000; i++) w.step(0.001);  // 1 分の退場より長く
        CHECK(!w.robots[1].onField());                  // 無効のまま（勝手に戻らない）
        const double t = w.time;
        const int blue = w.score[0];
        w.setEnabled(w.robots[1], true);
        CHECK(w.robots[1].onField());
        CHECK(w.time == t && w.score[0] == blue && blue == 1);  // 試合はそのまま
        w.setEnabled(w.robots[2], false);
        CHECK(!w.robots[2].onField());
        w.kickoff();
        CHECK(!w.robots[2].onField());                  // キックオフでも無効のまま
        // 入れる場所は選べる: キックオフの位置を選ぶと、その機体のキックオフの位置から入る
        const Vec2 home = w.robots[2].pos;
        w.robots[2].pos = {0.5, 0.5};
        w.setEnabled(w.robots[2], true, true);
        CHECK(w.robots[2].onField() && (w.robots[2].pos - home).len() < 1e-9);
        const bool practiceOn[4] = {true, false, false, false};
        World p(7);
        setupSlots(p, practiceOn, true);
        CHECK(p.robots.size() == 4 && p.robots[0].onField() && !p.robots[3].onField());
        CHECK(!p.p.out_of_bounds_rule && !p.p.goal_kickoff);  // 練習は審判なし
    }
    {   // 再生の速さは 0.25 刻みで 0.25〜8 倍（スライダー）。矢印キーは 0.25 ずつ。端ではそれ以上変わらない
        CHECK(std::fabs(snapPlaySpeed(3.13) - 3.25) < 1e-9);
        CHECK(std::fabs(snapPlaySpeed(0.05) - 0.25) < 1e-9);
        CHECK(std::fabs(snapPlaySpeed(9.0) - 8.0) < 1e-9);
        CHECK(std::fabs(stepPlaySpeed(1.0, +1) - 1.25) < 1e-9);
        CHECK(std::fabs(stepPlaySpeed(1.0, -1) - 0.75) < 1e-9);
        CHECK(std::fabs(stepPlaySpeed(0.25, -1) - 0.25) < 1e-9);
        CHECK(std::fabs(stepPlaySpeed(8.0, +1) - 8.0) < 1e-9);
        CHECK(std::fabs(stepPlaySpeed(0.1, +1) - 0.25) < 1e-9);  // 刻みに無い値からは、その向きの次の値へ
        CHECK(std::fabs(playSpeedFraction(0.25)) < 1e-9 && std::fabs(playSpeedFraction(8.0) - 1.0) < 1e-9);
    }
    {   // 既定の機体は、ルールの上限（直径 22cm）より 1mm 小さい 21.9cm（ぎりぎりで作らない、ふつうの機体）
        World w;
        CHECK(std::fabs(w.defaultShape().radius * 2 - 0.219) < 1e-9);
        CHECK(std::fabs(RobotShape{}.radius * 2 - 0.219) < 1e-9);
    }
    {   // 得点のあとは、キックオフの位置で 3 秒止まってから動き出す（時計は進む）
        World w = single(0, {0.0, 0.0}, omniDrive(0, 128, 0));
        w.p.goal_restart_wait = 3.0;
        w.ball.pos = {w.field.line_len / 2 + 0.03, 0.0};
        w.step(kDt);
        CHECK(w.score[0] == 1);
        CHECK(std::fabs(w.restartLeft() - 3.0) < 0.01);
        const Vec2 start = w.robots[0].pos, ball = w.ball.pos;
        run(w, 2.9);
        CHECK((w.robots[0].pos - start).len() < 1e-9 && (w.ball.pos - ball).len() < 1e-9);
        CHECK(w.restartLeft() > 0 && w.restartLeft() < 0.2);
        CHECK(w.time > 2.9);
        run(w, 0.5);
        CHECK(w.restartLeft() == 0);
        CHECK((w.robots[0].pos - start).len() > 0.05);  // 動き出した
    }
    {   // 手でボールを置く: 壁の外を指しても、壁の内側（ボールが壁にめり込まない所）に置く。中なら指した所のまま
        World w;
        const double ix = w.field.total_len / 2 - w.p.ball_radius, iy = w.field.total_wid / 2 - w.p.ball_radius;
        w.placeBall({5.0, -5.0});
        CHECK(std::fabs(w.ball.pos.x - ix) < 1e-9 && std::fabs(w.ball.pos.y + iy) < 1e-9);
        w.placeBall({-0.3, 0.2});
        CHECK(w.ball.pos.x == -0.3 && w.ball.pos.y == 0.2 && w.ball.vel.len() == 0);
    }
    {   // ラインセンサーの表示: 1 コマ進めたあとの last_sensor の白線の反応は、画面に描く今の位置で測ったものと同じ
        World w = single(0, {0.0, 0.0}, omniDrive(0, 128, 0));
        w.robots[0].pos = {w.field.line_len / 2 - 0.25, 0.65};
        w.p.out_of_bounds_rule = false;
        int mismatch = 0, seen = 0;
        for (int k = 0; k < 600; k++) {
            w.step(kDt);
            const Robot& r = w.robots[0];
            for (int i = 0; i < r.shape.line_count; i++) {
                seen += r.last_sensor.line[i];
                mismatch += r.last_sensor.line[i] != w.onLine(w.lineSensorPos(r, i));
            }
        }
        CHECK(seen > 0);
        CHECK(mismatch == 0);
    }
    {   // 止めている間に手で白線の上へ動かしても、測り直せば表示の反応がその位置のものになる
        World w = single(0, {0.0, 0.0}, Command{});
        w.step(kDt);
        Robot& r = w.robots[0];
        CHECK(!r.last_sensor.line[0]);
        r.pos = {(w.field.line_len - w.field.line_thick) / 2 - r.shape.line_ring_radius, 0.65};  // 正面のセンサー（0 番）が外の白線の上
        w.refreshSensors();
        CHECK(r.last_sensor.line[0]);
    }
    {   // キックオフ: キックオフしない側の機体は、センターサークルにかからない所に置く（する側はそのまま）。
        // 中立のキックオフでは、どちらのチームもサークルの外。得点のあとは、点を取られた側のキックオフ
        auto inCircle = [](const World& w, const Robot& r) { return r.pos.len() < w.field.center_circle_d / 2 + r.shape.radius; };
        World w;
        setupTwoVsTwo(w);
        int blueIn = 0, yellowIn = 0;
        for (const Robot& r : w.robots) (r.team == 0 ? blueIn : yellowIn) += inCircle(w, r);
        CHECK(blueIn == 0 && yellowIn == 0);  // 中立: 両チームともサークルの外
        for (const Robot& r : w.robots) CHECK(r.team == 0 ? r.pos.x < 0 : r.pos.x > 0);  // 自陣のまま
        w.kickoff(0);
        blueIn = yellowIn = 0;
        for (const Robot& r : w.robots) (r.team == 0 ? blueIn : yellowIn) += inCircle(w, r);
        CHECK(blueIn > 0 && yellowIn == 0);
        for (const Robot& r : w.robots) CHECK(r.team == 0 ? r.pos.x < 0 : r.pos.x > 0);  // 自陣のまま
        w.kickoff(1);
        blueIn = yellowIn = 0;
        for (const Robot& r : w.robots) (r.team == 0 ? blueIn : yellowIn) += inCircle(w, r);
        CHECK(blueIn == 0 && yellowIn > 0);
        // 青の得点 → 黄のキックオフ
        w.kickoff(-1);
        w.p.goal_kickoff = true;
        w.ball.pos = {w.field.line_len / 2 + 0.03, 0.0};
        w.step(kDt);
        CHECK(w.score[0] == 1);
        blueIn = yellowIn = 0;
        for (const Robot& r : w.robots) (r.team == 0 ? blueIn : yellowIn) += inCircle(w, r);
        CHECK(blueIn == 0 && yellowIn > 0);
    }
    {   // ダブルアタッカー: 2 台ともアタッカーの頭脳で動く（ディフェンスの機体は、自陣の少し前に置く）
        World w;
        TeamBrain two;
        two.double_attacker = true;
        addTeam(w, 0, 2, two);
        CHECK(w.robots.size() == 2);
        CHECK(std::string(w.robots[0].ctrl->name()) == std::string(w.robots[1].ctrl->name()));
        CHECK(std::string(w.robots[1].ctrl->name()).find("Attacker") != std::string::npos);
        World normal;
        addTeam(normal, 0, 2);
        CHECK(std::string(normal.robots[1].ctrl->name()).find("Defender") != std::string::npos);
    }
    {   // 処理の遅れ: 頭脳の指令は、決めた時間だけ遅れてモーターに届く（機体ごとにも決められる）
        Command go = omniDrive(0, 255, 0);
        World w = single(0, {0, 0}, go);
        w.p.brain_delay = 0.05;
        run(w, 0.04);
        CHECK(w.robots[0].vel.len() < 1e-9);  // まだ届いていない
        run(w, 0.06);
        CHECK(w.robots[0].vel.len() > 0.1);
        World now = single(0, {0, 0}, go);  // 既定（遅れなし）なら、すぐ動き出す
        run(now, 0.04);
        CHECK(now.robots[0].vel.len() > 0.1);
        World own = single(0, {0, 0}, go);  // 機体ごとの値が Params より優先
        own.p.brain_delay = 0.05;
        own.robots[0].delay = 0;
        run(own, 0.04);
        CHECK(own.robots[0].vel.len() > 0.1);
    }
    {   // 練習: 白線の外に出た機体は、内側の一番近い所（機体がまるごと線の内側）へ戻せる
        World w = single(0, {0, 0}, Command{});
        Robot& r = w.robots[0];
        const double lx = w.field.line_len / 2, ly = w.field.line_wid / 2, rad = r.shape.radius;
        r.pos = {lx + 0.05, 0.2};
        r.vel = {0.5, 0};
        CHECK(w.outsideLines(r));
        w.bringInside(r);
        CHECK(!w.outsideLines(r));
        CHECK(std::fabs(r.pos.x - (lx - rad)) < 1e-9 && std::fabs(r.pos.y - 0.2) < 1e-9);
        CHECK(r.vel.len() < 1e-9);
        r.pos = {-lx - 0.03, -ly - 0.04};  // 角の外からは、角の内側へ
        w.bringInside(r);
        CHECK(std::fabs(r.pos.x - (-lx + rad)) < 1e-9 && std::fabs(r.pos.y - (-ly + rad)) < 1e-9);
    }
    {   // 練習: 自動で戻す設定なら、白線の外に 3 秒いた機体を内側へ戻す（それまでは戻さない）
        World w = single(0, {0, 0}, Command{});
        w.p.out_of_bounds_rule = false;
        w.p.auto_return_time = 3.0;
        const double lx = w.field.line_len / 2;
        w.robots[0].pos = {lx + 0.05, 0.5};  // ゴールの前を避ける
        run(w, 2.9);
        CHECK(w.outsideLines(w.robots[0]));
        run(w, 0.2);
        CHECK(!w.outsideLines(w.robots[0]));
        World off = single(0, {0, 0}, Command{});  // 既定（0）では戻さない
        off.p.out_of_bounds_rule = false;
        off.robots[0].pos = {lx + 0.05, 0.5};
        run(off, 3.2);
        CHECK(off.outsideLines(off.robots[0]));
    }
    {   // 審判: 壁際で止まったボールは、しばらくすると近くの中立点へ戻される
        World w = single(0, {-0.8, -0.6}, Command{});
        w.ball.pos = {0.5, 0.60};
        run(w, w.p.no_progress_time + 0.1);
        CHECK(w.ball_resets == 1);
        CHECK(std::fabs(w.ball.pos.x - w.field.neutralX()) < 1e-9 && std::fabs(w.ball.pos.y - w.field.neutralY()) < 1e-9);
        // 続けて進展なしになったら、同じ所で固まり続けないよう、別の空いた中立点に置き直す
        Vec2 first = w.ball.pos;
        run(w, w.p.no_progress_time + 0.1);
        CHECK(w.ball_resets == 2);
        CHECK((w.ball.pos - first).len() > 0.1);
    }
    {   // 場外: 壁に触れたら退場。1 分後、ボールから一番遠い中立点に自ゴール向きで戻る
        World w = single(0, {0, 0.5}, omniDrive(270, 150, 0));  // 左（+y）の壁へ走る
        w.ball.pos = {0.9, 0.6};
        w.p.no_progress_time = 1e9;  // この確認では審判のボール戻しを止める
        run(w, 1.0);
        Robot& r = w.robots[0];
        CHECK(!r.onField() && r.penalties == 1);
        CHECK(std::fabs(r.penalty_left - (60.0 - 1.0)) < 1.0);
        // 退場中はボールに触れない・ほかのロボットの視界もふさがない
        run(w, 58.0);
        CHECK(!r.onField());
        // 止まる指令に差し替えてから復帰させる（走り続けるとまた壁に当たるため）
        r.ctrl = std::make_unique<FnController>([](const SensorData&) { return Command{}; });
        run(w, 2.0);
        CHECK(r.onField() && r.penalties == 1);
        CHECK(std::fabs(r.pos.x + w.field.neutralX()) < 1e-6 && std::fabs(r.pos.y + w.field.neutralY()) < 1e-6);
        CHECK(std::fabs(std::fabs(r.last_sensor.heading_deg) - 180) < 1.0);
    }
    {   // 場外: ペナルティエリアに「完全に」入ったら退場。一部がはみ出ていれば退場にならない
        World w;
        w.ball.pos = {0, 0.5};
        w.p.no_progress_time = 1e9;
        double lx = w.field.line_len / 2;
        w.addRobot(0, {lx - 0.12, 0.0}, nullptr, "IN");       // 丸ごと中
        w.addRobot(0, {lx - 0.30, 0.0}, nullptr, "EDGE");     // 前の線をまたいでいる
        w.addRobot(1, {-(lx - 0.12), 0.35}, nullptr, "SIDE"); // 横の線をまたいでいる
        w.addRobot(1, {-(lx - 0.12), -0.20}, nullptr, "IN2"); // 自陣側でも同じ
        run(w, 0.01);
        CHECK(!w.robots[0].onField());
        CHECK(w.robots[1].onField());
        CHECK(w.robots[2].onField());
        CHECK(!w.robots[3].onField());
        // キックオフになれば退場中でも戻れる
        w.kickoff();
        CHECK(w.robots[0].penalty_left <= 0);
    }
    {   // 場外: 相手ロボットに押されているときは退場にしない（pushed out）
        World w;
        w.ball.pos = {0, 0.5};
        double wy = w.field.total_wid / 2;
        w.addRobot(0, {0.0, -(wy - 0.11)}, nullptr, "V");   // 壁に触れている
        w.addRobot(1, {0.0, -(wy - 0.33)}, nullptr, "P");   // その内側に相手が接している
        run(w, 0.01);
        CHECK(w.robots[0].onField());
    }
    {   // 場外: 相手にボール越しに押し込まれているときも退場にしない
        World w;
        double lx = w.field.line_len / 2;
        w.addRobot(0, {-(lx - 0.12), 0.0}, nullptr, "V");                 // 自陣ペナルティエリアに丸ごと入っている
        w.ball.pos = {-(lx - 0.12) + 0.11 + 0.021 + 0.005, 0.0};          // その正面にボール
        w.addRobot(1, {w.ball.pos.x + 0.021 + 0.11 + 0.005, 0.0}, nullptr, "P");  // ボールの向こうに相手
        run(w, 0.01);
        CHECK(w.robots[0].onField());
        CHECK(w.robots[0].pushed_out && w.ref_log.back().kind == RefEvent::PushedOut);
        // 押していた相手が離れても退場にはならず、エリアに一部だけかかる位置へ戻される
        w.robots[1].pos = {0.3, 0.5};
        w.ball.pos = {0.5, 0.5};
        run(w, 0.01);
        CHECK(w.robots[0].onField() && w.robots[0].penalties == 0 && !w.robots[0].pushed_out);
        CHECK(!w.fullyInPenaltyArea(w.robots[0]) && w.partlyInPenaltyArea(w.robots[0]));
        run(w, 1.0);
        CHECK(w.robots[0].onField() && w.robots[0].penalties == 0);
        // 壁の場合も同じく、壁から離れた位置へ戻される
        World v;
        double wy = v.field.total_wid / 2;
        v.ball.pos = {0, 0.5};
        v.addRobot(0, {0.0, -(wy - 0.11)}, nullptr, "V");
        v.addRobot(1, {0.0, -(wy - 0.33)}, nullptr, "P");
        run(v, 0.01);
        v.robots[1].pos = {0.5, 0.0};
        run(v, 0.01);
        CHECK(v.robots[0].onField() && !v.touchingWall(v.robots[0]) && v.robots[0].penalties == 0);
    }
    {   // 自動審判を切ると、壁に触れても退場にならず、止まったボールも戻されない
        World w = single(0, {0, 0.5}, omniDrive(270, 150, 0));
        w.p.out_of_bounds_rule = false;
        w.p.auto_lack_of_progress = false;
        w.ball.pos = {0.9, 0.6};
        run(w, 6.0);
        CHECK(w.robots[0].onField() && w.robots[0].penalties == 0);
        CHECK(w.touchingWall(w.robots[0]));
        CHECK(w.ball_resets == 0);
        // 手動の判定: 退場 → 復帰、進展なし
        w.sendOff(w.robots[0], "manual");
        CHECK(!w.robots[0].onField() && w.robots[0].penalties == 1);
        w.returnRobot(w.robots[0]);
        CHECK(w.robots[0].onField());
        w.placeBallNeutral();
        CHECK(w.ball_resets == 1);
        CHECK(std::fabs(w.ball.pos.x - w.field.neutralX()) < 1e-9 && std::fabs(w.ball.pos.y - w.field.neutralY()) < 1e-9);
    }
    {   // 得点を人が決める設定: ゴールに入っても何も起きず、awardGoal で得点とキックオフになる
        World w = single(0, {-0.5, 0.3}, Command{});
        w.p.goal_kickoff = false;
        w.p.auto_lack_of_progress = false;
        w.ball.pos = {w.field.line_len / 2 - 0.05, 0};
        w.ball.vel = {2.0, 0};
        run(w, 1.0);
        CHECK(w.score[0] == 0 && w.score[1] == 0);
        CHECK(w.ball.pos.x > 0.5);  // 中央へ戻されていない（奥の壁で跳ね返って出てくることはある）
        w.awardGoal(0);
        CHECK(w.score[0] == 1 && w.score[1] == 0);
        CHECK(w.ref_log.size() == 1 && w.ref_log.back().kind == RefEvent::Goal && w.ref_log.back().team == 0 && w.ref_log.back().score[0] == 1);
        w.sendOff(w.robots[0], "manual");
        CHECK(w.ref_log.back().kind == RefEvent::OutOfBounds && w.ref_log.back().reason == "manual" && w.ref_log.back().label == "T");
        w.kickoff();
        CHECK(w.ref_log.back().kind == RefEvent::Kickoff && w.robots[0].onField());
        CHECK(std::fabs(w.ball.pos.x) < 1e-9);       // キックオフでボールが中央へ
        w.awardGoal(1);
        CHECK(w.score[1] == 1);
    }
    {   // 練習モード: ゴールに入っても得点にならず、ボールもロボットも動かされない
        World w;
        setupPractice(w, false);
        Vec2 robotBefore = w.robots[0].pos;
        w.robots[0].ctrl = nullptr;
        w.ball.pos = {w.field.line_len / 2 - 0.05, 0};
        w.ball.vel = {0.5, 0};  // 奥の壁で跳ね返って出てこない程度の速さ
        run(w, 1.0);
        CHECK(w.score[0] == 0 && w.score[1] == 0);
        CHECK(w.ball.pos.x > w.field.line_len / 2);  // ゴールの中に残っている
        CHECK((w.robots[0].pos - robotBefore).len() < 1e-9);
    }
    {   // キックオフのボール: ずらす幅を 0 にすると真ん中、既定では ±5 cm の中でずれる
        World w(7);
        w.p.kickoff_ball_jitter = 0;
        w.kickoff();
        CHECK(w.ball.pos.len() < 1e-12);
        w.p.kickoff_ball_jitter = 0.05;
        w.kickoff();
        CHECK(std::fabs(w.ball.pos.x) < 1e-12 && std::fabs(w.ball.pos.y) <= 0.05);
    }
    {   // ボール固定: ロボットが体当たりしても動かない
        World w = single(0, {-0.3, 0}, omniDrive(0, 200, 0));
        w.p.out_of_bounds_rule = false;
        w.ball.pos = {0.2, 0};
        w.ball_fixed = true;
        run(w, 1.0);
        CHECK(std::fabs(w.ball.pos.x - 0.2) < 1e-9 && std::fabs(w.ball.pos.y) < 1e-9);
        CHECK(w.robots[0].pos.x < 0.2 - w.p.robot_radius);  // ボールの手前で止められている
    }
    {   // お手本アタッカーの回り込み: 真後ろに固定したボールの向こう側へ回って正面に捉える
        World w;
        setupPractice(w, false);
        w.ball.pos = {-0.20, 0.0};
        w.ball_fixed = true;
        run(w, 4.0);
        CHECK(w.robots[0].pos.x < w.ball.pos.x);  // ボールより自ゴール側に回り込んだ
        CHECK(std::fabs(wrap180(w.robots[0].last_sensor.ball_angle)) < 30);
    }
    {   // 持ち上げ中のロボットは、ボールを押さず、蹴れず、視界もふさがず、場外にもならない
        Command kick = omniDrive(0, 200, 0);
        kick.kick = true;
        World w = single(0, {0, 0}, kick);
        w.addRobot(0, {-0.5, 0}, nullptr, "W");  // 見ている側
        w.robots[0].held = true;
        w.ball.pos = {0.05, 0};                  // 持ち上げたロボットに重なる位置
        run(w, 0.5);
        CHECK(std::fabs(w.ball.pos.x - 0.05) < 1e-9 && w.ball.vel.len() < 1e-9);
        CHECK(w.robots[0].pos.len() < 1e-9);     // 自分でも動かない
        CHECK(w.sense(w.robots[1]).ball_found);  // 間にいても視界をふさがない
        w.robots[0].pos = {0, w.field.total_wid / 2 - 0.05};  // 壁にめり込む位置
        run(w, 0.1);
        CHECK(w.robots[0].onField() && w.robots[0].penalties == 0);
        // 置いたら普通に戻る: 壁際なので場外になる
        w.robots[0].held = false;
        run(w, 0.1);
        CHECK(!w.robots[0].onField());
    }
    {   // 台数の指定: 試合は各 1〜2 台、練習は青 1〜2 台 + 黄 0〜2 台
        auto count = [](const World& w, int team) {
            int n = 0;
            for (const Robot& r : w.robots) n += r.team == team;
            return n;
        };
        World a; setupMatch(a, 1, 2);
        CHECK(count(a, 0) == 1 && count(a, 1) == 2);
        CHECK(a.robots[0].label == "A0");  // 1 台ならアタッカー
        World b; setupMatch(b, 0, 5);      // 範囲外は 1〜2 に丸める
        CHECK(count(b, 0) == 1 && count(b, 1) == 2);
        World c; setupPractice(c, true, 1, 0);
        CHECK(c.robots.size() == 1 && c.robots[0].label == "D0");
        World d; setupPractice(d, true, 2, 1);
        CHECK(count(d, 0) == 2 && count(d, 1) == 1);
        CHECK(d.robots[0].label == "D0" && d.robots[1].label == "A0");  // 選んだ役割が先頭
        // 1 対 1 でも試合が壊れずに進む
        run(a, 20.0);
        CHECK(std::isfinite(a.ball.pos.x));
    }
    {   // ドリブラー: 回していれば、横へ動いてもボールがついてくる。止めていれば置いていく
        for (bool dribble : {true, false}) {
            Command c = omniDrive(90, 120, 0);  // 真横（右）へ動く
            c.dribble = dribble;
            World w = single(0, {0, 0.3}, c);
            w.p.out_of_bounds_rule = false;
            w.ball.pos = {w.p.robot_radius + w.p.ball_radius + 0.002, 0.3};
            run(w, 0.4);
            double gap = (w.ball.pos - w.robots[0].pos).len();
            if (dribble) CHECK(w.isCaught(w.robots[0]));
            else CHECK(gap > 0.2);
        }
    }
    {   // ボールの取り合いは公平: 同じ機体が向かい合って同時にボールを捕まえたら、登録した順番に関係なく真ん中で釣り合う
        for (bool blueFirst : {true, false}) {
            Command c;
            c.dribble = true;
            World w;
            const double x = w.p.robot_radius + w.p.ball_radius + 0.01;  // 2 台とも、ボールまで 1 cm
            for (bool blue : {blueFirst, !blueFirst})
                w.addRobot(blue ? 0 : 1, {blue ? -x : x, 0}, std::make_unique<FnController>([c](const SensorData&) { return c; }), "T");
            w.ball.pos = {0, 0};
            run(w, 0.5);
            CHECK(std::fabs(w.ball.pos.x) < 0.002);
        }
    }
    {   // ドリブラーを回したままでも、蹴ればボールは離れて飛んでいく
        Command c;
        c.dribble = true;
        c.kick = true;
        World w = single(0, {0, 0}, c);
        w.p.kick_speed = 3.0;
        w.p.ball_friction = 0.5;
        w.ball.pos = {w.p.robot_radius + w.p.ball_radius + 0.002, 0};
        run(w, 0.2);
        CHECK(w.ball.pos.x > 0.4);
    }
    {   // 前カメラ: 正面の近くにあるボールだけ見える
        World w = single(0, {0, 0}, Command{});
        w.ball.pos = {0.4, 0.1};
        SensorData s = w.sense(w.robots[0]);
        CHECK(s.cam_ball_seen && s.cam_ball_angle < 0 && std::fabs(s.cam_ball_dist - std::sqrt(0.17)) < 1e-9);
        w.ball.pos = {0.0, 0.4};  // 真横は視野の外
        CHECK(!w.sense(w.robots[0]).cam_ball_seen);
        w.ball.pos = {1.0, 0.0};  // 遠すぎる
        CHECK(!w.sense(w.robots[0]).cam_ball_seen);
    }
    // AIR（対戦用）: 配る版に入れた、組み立て済みの AIR（opponents/air/<OS>/）が、この OS で読み込めて動く
    if (airOpponentAvailable(AirRole::Attack) && airOpponentAvailable(AirRole::Defence)) {
        {   // 名前が届き、台ごとに別々に動く
            auto a = makeAirOpponent(AirRole::Attack, 0);
            auto d = makeAirOpponent(AirRole::Defence, 1);
            CHECK(a && std::string(a->name()) == "AIR Attack (DCX)");
            CHECK(d && std::string(d->name()) == "AIR Defence (RE)");
        }
        {   // アタッカー: 斜め前のボールに寄っていく
            World w;
            w.p.out_of_bounds_rule = false;
            w.addRobot(0, {-0.20, 0}, makeAirOpponent(AirRole::Attack, 0), "A0");
            w.kickoff();
            w.ball.pos = {0.3, 0.2};
            double closest = 1e9;
            for (int i = 0; i < 4000; i++) {
                w.step(kDt);
                closest = std::min(closest, (w.ball.pos - w.robots[0].pos).len());
            }
            CHECK(closest < 0.15);
        }
        {   // ディフェンス: 自ゴールの前で、ボールのある側へ寄る
            World w;
            w.p.out_of_bounds_rule = false;
            w.p.auto_lack_of_progress = false;
            w.addRobot(0, {-0.80, 0}, makeAirOpponent(AirRole::Defence, 0), "D0");
            w.kickoff();
            w.ball.pos = {0.0, 0.3};
            w.ball_fixed = true;
            run(w, 3.0);
            CHECK(w.robots[0].pos.x < -0.5 && w.robots[0].pos.y > 0.05);
            CHECK(std::fabs(w.robots[0].last_sensor.heading_deg) < 15);
        }
        {   // AIR 同士の 2 対 2 を 30 秒: 数値が壊れない
            World w(2);
            for (int team = 0; team < 2; team++) {
                double sgn = team == 0 ? -1.0 : 1.0;
                w.addRobot(team, {sgn * 0.25, 0.0}, makeAirOpponent(AirRole::Attack, team), team == 0 ? "A0" : "A1");
                w.addRobot(team, {sgn * 0.80, 0.0}, makeAirOpponent(AirRole::Defence, team), team == 0 ? "D0" : "D1");
            }
            w.kickoff();
            run(w, 30.0);
            bool ok = std::isfinite(w.ball.pos.x);
            for (const Robot& r : w.robots) ok = ok && r.ctrl && std::isfinite(r.pos.x) && std::isfinite(r.theta);
            CHECK(ok);
        }
    } else {
        std::printf("(AIR opponent not included: skipping its tests)\n");
    }
    // ロボットの形: 車輪の数や位置を変えても、指令どおりに動く
    {
        struct Pose { Vec2 pos; double theta; };
        auto drive = [](std::vector<double> wheels, double angle, double turn, double speed = 150) {
            World w;
            w.ball.pos = {0.0, 0.8};
            w.addRobot(0, {-0.5, 0}, std::make_unique<FnController>([=](const SensorData& s) { return omniDrive(s, angle, speed, turn); }), "T");
            w.robots[0].shape.wheel_angle_deg = wheels;
            run(w, 0.5);
            return Pose{w.robots[0].pos, w.robots[0].theta};
        };
        Pose three = drive({60, 180, 300}, 0, 0);  // 3 輪で前進
        CHECK(three.pos.x > -0.5 + 0.2 && std::fabs(three.pos.y) < 0.01 && std::fabs(three.theta) < 0.01);
        Pose side = drive({60, 180, 300}, 90, 0);  // 3 輪で右へ（チーム 0 は +x 向きなので -y へ）
        CHECK(side.pos.y < -0.15 && std::fabs(side.pos.x + 0.5) < 0.01 && std::fabs(side.theta) < 0.01);
        Pose spin = drive({0, 72, 144, 216, 288}, 0, 100, 0);  // 5 輪で右旋回（上から見て時計回り = theta が減る）
        CHECK(spin.theta < -0.5 && (spin.pos - Vec2{-0.5, 0}).len() < 0.01);
        Pose four = drive({45, 135, 225, 315}, 0, 0);  // 既定の 4 輪と同じ
        CHECK(four.pos.x > -0.5 + 0.2 && std::fabs(four.pos.y) < 0.01);
    }
    {   // ロボットの大きさ: 小さいロボットは、壁にそのぶん近づける
        World w;
        w.p.out_of_bounds_rule = false;
        w.ball.pos = {0.0, 0.8};
        w.addRobot(0, {0.9, 0.6}, std::make_unique<FnController>([](const SensorData&) { return omniDrive(0, 200, 0); }), "T");
        w.robots[0].shape.radius = 0.08;
        run(w, 2.0);
        CHECK(std::fabs(w.robots[0].pos.x - (w.field.total_len / 2 - 0.08)) < 0.005);
        CHECK(w.touchingWall(w.robots[0]));
    }
    // チームの設定ファイル（examples/teams/）
    {
        TeamBrain t;
        std::string err;
        CHECK(loadTeamFile(RCJ_EXAMPLES_DIR "/teams/example.team", t, err));
        CHECK(t.kind == Brain::Plugin && t.name == "Example");
        CHECK(std::filesystem::equivalent(t.plugin[0], RCJ_EXAMPLES_DIR "/brain") && t.plugin[1] == t.plugin[0]);
        CHECK(t.robot[0].custom_shape && std::fabs(t.robot[0].shape.radius - 0.11) < 1e-9 && t.robot[0].shape.line_count == 32);
        CHECK(t.robot[0].kick_speed == 1.6 && t.robot[1].kick_speed == 0);  // [defender] には書いていない

        CHECK(loadTeamFile(RCJ_EXAMPLES_DIR "/teams/three_wheels.team", t, err));
        CHECK(t.robot[1].shape.wheel_angle_deg.size() == 3 && std::fabs(t.robot[1].shape.radius - 0.09) < 1e-9);
        {   // 3 輪・小さめのロボットで、差し込んだ頭脳と 2 対 2。形が反映され、数値も壊れない
            std::string log;  // 頭脳のフォルダ（examples/brain）は、取ってきたばかりの PC ではまだビルドされていない
            CHECK(buildBrainProject(t.plugin[0], log));
            World w(3);
            setupMatch(w, 2, 2, t, Brain::Sample);
            CHECK(w.robots[0].shape.wheel_angle_deg.size() == 3 && w.robots[0].shape.line_count == 16);
            CHECK(w.robots[2].shape.wheel_angle_deg.size() == 4);  // 相手は既定の形
            CHECK(std::string(w.robots[0].ctrl->name()) == "Example Attacker");
            run(w, 20.0);
            bool ok = std::isfinite(w.ball.pos.x);
            for (const Robot& r : w.robots) ok = ok && std::isfinite(r.pos.x) && std::isfinite(r.theta);
            CHECK(ok);
            CHECK(w.robots[0].last_sensor.line_count == 16 && w.robots[0].last_sensor.wheel_count == 3);
        }

        // 書き方がおかしいときは、何行目かを教えてくれる
        auto bad = [&](const char* text) {
            std::string path = (std::filesystem::temp_directory_path() / "rcj_sim_test.team").string();
            std::ofstream(path) << text;
            TeamBrain b;
            std::string e;
            bool ok = loadTeamFile(path, b, e);
            removeQuietly(path);
            return ok ? std::string() : e;
        };
        CHECK(bad("name = X\nspeed = 2\n").find("2 行目") == 0);         // 知らない名前
        CHECK(bad("[goalie]\n").find("1 行目") == 0);                     // 知らない区切り
        CHECK(bad("diameter_cm = 40\n").find("1 行目") == 0);             // 大きすぎる
        CHECK(bad("wheels_deg = 90\n").find("1 行目") == 0);              // 車輪 1 個
        CHECK(!bad("[attacker]\nbrain = air\n").empty());                 // air が片方だけ
        CHECK(bad("# メモだけ\n\nline_sensors = 24  # 24 個\n").empty());  // メモと空行は読み飛ばす
        CHECK(bad("delay_ms = 30\n").empty());                         // 処理の遅れ [ms]
        CHECK(bad("delay_ms = 900\n").find("1 行目") == 0);             // 長すぎる
        CHECK(bad("front_cam_fov_deg = 70\nback_cam_fov_deg = 120\n").empty());  // カメラの視野角
        CHECK(bad("front_cam_fov_deg = 300\n").find("1 行目") == 0);
        CHECK(bad("double_attacker = yes\n").empty());                  // ダブルアタッカー
        CHECK(bad("double_attacker = maybe\n").find("1 行目") == 0);    // yes か no だけ
        CHECK(bad("[defender]\ndouble_attacker = yes\n").find("2 行目") == 0);  // チーム全体の設定なので先頭だけ

        // 保存: 形と速さの行だけを書き直し、メモの行や brain の行は残す。読み込み直すと同じ形になる
        std::string path = (std::filesystem::temp_directory_path() / "rcj_sim_save.team").string();
        std::ofstream(path) << "# 大事なメモ\nname = Saved\nbrain = sample\ndiameter_cm = 20\n[defender]\nmass_kg = 1.0  # 軽い\n";
        TeamBrain s;
        CHECK(loadTeamFile(path, s, err));
        s.robot[0].shape.wheel_angle_deg = {0, 120, 240};
        s.robot[0].max_wheel_speed = 2.5;
        s.robot[1].shape.line_count = 20;
        s.robot[1].delay = 0.03;
        s.robot[1].front_cam_fov = 75;
        s.double_attacker = true;
        CHECK(saveTeamFile(path, s, err));
        TeamBrain back;
        CHECK(loadTeamFile(path, back, err));
        CHECK(back.name == "Saved" && back.kind == Brain::Sample);
        CHECK(back.robot[0].shape.wheel_angle_deg.size() == 3 && back.robot[0].max_wheel_speed == 2.5);
        CHECK(std::fabs(back.robot[0].shape.radius - 0.10) < 1e-9 && std::fabs(back.robot[1].shape.radius - 0.10) < 1e-9);
        CHECK(back.robot[1].shape.line_count == 20 && std::fabs(back.robot[1].shape.mass - 1.0) < 1e-9);
        CHECK(std::fabs(back.robot[1].delay - 0.03) < 1e-9 && back.robot[0].delay < 0);  // 遅れは書いた機体だけ
        CHECK(back.robot[1].front_cam_fov == 75 && back.robot[0].front_cam_fov == 0);    // 視野角も書いた機体だけ
        CHECK(back.double_attacker);
        back.double_attacker = false;  // 切って保存し直すと、その行は消える
        CHECK(saveTeamFile(path, back, err));
        TeamBrain again;
        CHECK(loadTeamFile(path, again, err) && !again.double_attacker);
        {   // 読み終わったら閉じる（Windows は開いたままのファイルを消せない）
            std::ifstream saved(path);
            std::string text((std::istreambuf_iterator<char>(saved)), std::istreambuf_iterator<char>());
            CHECK(text.find("# 大事なメモ") == 0 && text.find("brain = sample") != std::string::npos);
        }
        removeQuietly(path);
        // 新しく作るときは name と brain も書く（場所はファイルからの相対）
        TeamBrain fresh(Brain::Plugin);
        fresh.name = "New";
        fresh.plugin[0] = fresh.plugin[1] = (std::filesystem::temp_directory_path() / "my_brain" / "brain.py").string();
        fresh.robot[0].custom_shape = true;
        CHECK(saveTeamFile(path, fresh, err));
        CHECK(loadTeamFile(path, back, err) && back.name == "New" && back.kind == Brain::Plugin);
        CHECK(std::filesystem::path(back.plugin[0]).filename() == "brain.py" && back.robot[0].custom_shape && !back.robot[1].custom_shape);
        removeQuietly(path);
    }
    {   // つなぎ役のお手本（examples/firmware）: 実機のプログラムを書き換えずに動かし、斜め前のボールを取りに行って蹴る
        auto b = makePluginBrain(RCJ_FIRMWARE_BRAIN, 0, false, World().defaultShape());
        CHECK(b && std::string(b->name()) == "Firmware Example");
        World w;
        w.p.out_of_bounds_rule = false;
        w.addRobot(0, {-0.20, 0}, makePluginBrain(RCJ_FIRMWARE_BRAIN, 0, false, w.defaultShape()), "A0");
        w.kickoff();
        w.ball.pos = {0.3, 0.2};
        double closest = 1e9;
        for (int i = 0; i < 8000; i++) {
            w.step(kDt);
            closest = std::min(closest, (w.ball.pos - w.robots[0].pos).len());
        }
        CHECK(closest < 0.15);  // ボールに触れるところまで寄った（シリアルのボール、IMU、モーターのピンがつながっている）
        int kicks = 0;          // 保持センサーのピンを見て、キッカーのピンで蹴った
        int dribbles = 0;       // Servo で ESC に書いたパルス幅を見て、ドリブラーを回した
        for (const RobotEvent& e : w.robot_log) {
            kicks += e.kind == RobotEvent::Kick;
            dribbles += e.kind == RobotEvent::DribbleOn;
        }
        CHECK(kicks >= 1);
        CHECK(dribbles >= 1);
    }
    // 差し込んだ頭脳の git の版: ブランチごとに取り出して使え、元のフォルダ（いまのファイルとブランチ）は変わらない。
    // Python のお手本を小さな git の倉庫に入れて試す。git か Python が無い PC では飛ばす
    if (!captureCommand("python3 --version").empty() && !captureCommand("git --version").empty()) {
        namespace fs = std::filesystem;
        fs::path repo = fs::temp_directory_path() / "rcj_git_version_test";
        removeQuietly(repo);
        fs::path dir = repo / "brains";  // 倉庫の一部のフォルダでもよい
        fs::create_directories(dir);
        for (const char* f : {"brain.py", "rcj_brain.py"})
            fs::copy_file(fs::path(RCJ_EXAMPLES_DIR "/brain_python") / f, dir / f);
        auto rename = [&](const char* to) {  // お手本の名前（アタッカー）を書き換える
            std::ifstream in(dir / "brain.py");
            std::string text((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
            text.replace(text.find("\"Python Attacker\""), 17, std::string("\"") + to + "\"");
            std::ofstream(dir / "brain.py") << text;
        };
        std::string log;
        const std::string g = "git -C " + shellQuote(repo.string()) + " -c user.name=t -c user.email=t@example.com ";
        CHECK(runCommand(g + "init -q -b main && " + g + "add -A && " + g + "commit -q -m first", log));
        rename("Branch Attacker");
        CHECK(runCommand(g + "checkout -q -b renamed && " + g + "commit -q -am renamed && " + g + "checkout -q main", log));
        rename("Dirty Attacker");  // 保存していない変更
        const std::string py = (dir / "brain.py").string();
        auto nameOf = [](const std::string& path) {
            auto b = makePluginBrain(path, 0, false, World().defaultShape());
            return std::string(b ? b->name() : "");
        };
        std::vector<GitVersion> vs = listBrainVersions(py);
        int branches = 0;
        for (const GitVersion& v : vs) branches += v.branch && (v.ref == "main" || v.ref == "renamed");
        CHECK(branches == 2 && vs.size() == 4);  // ブランチ 2 つとコミット 2 つ
        std::string commit, path;
        CHECK(buildBrainVersion(py, "renamed", commit, path, log) && commit.size() == 40);
        CHECK(fs::path(path).filename() == "brain.py" && nameOf(path) == "Branch Attacker");
        CHECK(buildBrainVersion(py, "main", commit, path, log) && nameOf(path) == "Python Attacker");
        CHECK(nameOf(py) == "Dirty Attacker");  // いまのファイルはそのまま
        CHECK(captureCommand(g + "rev-parse --abbrev-ref HEAD") == "main");
        CHECK(!buildBrainVersion(py, "no-such-branch", commit, path, log) && path.empty());
        CHECK(listBrainVersions("run: python3 brain.py").empty());
        removeQuietly(repo);
    }
    // シミュレーターの更新: 取ってきた元（GitHub の代わりの小さな倉庫）に新しいコミットができたら数え、
    // 取り込むと最新になる。保存していない変更があるときと、手元だけのコミットがあるときは何も変えない。git が無い PC では飛ばす
    if (!captureCommand("git --version").empty()) {
        namespace fs = std::filesystem;
        const fs::path root = fs::temp_directory_path() / "rcj_self_update_test";
        removeQuietly(root);
        fs::create_directories(root);
        const std::string origin = (root / "origin").string(), mine = (root / "mine").string(), other = (root / "other").string();
        auto g = [](const std::string& dir) { return "git -C " + shellQuote(dir) + " -c user.name=t -c user.email=t@example.com "; };
        std::string log;
        CHECK(runCommand("git init -q --bare -b main " + shellQuote(origin), log));
        CHECK(runCommand("git clone -q " + shellQuote(origin) + " " + shellQuote(other), log));
        std::ofstream(fs::path(other) / "a.txt") << "1\n";
        CHECK(runCommand(g(other) + "add -A && " + g(other) + "commit -q -m one && " + g(other) + "push -q origin main", log));
        CHECK(runCommand("git clone -q " + shellQuote(origin) + " " + shellQuote(mine), log));

        UpdateCheck c = checkForUpdate(mine);
        CHECK(c.ok && c.behind == 0);  // 入れたばかりは最新
        std::ofstream(fs::path(other) / "a.txt") << "2\n";
        CHECK(runCommand(g(other) + "commit -q -am two && " + g(other) + "push -q origin main", log));
        c = checkForUpdate(mine);
        CHECK(c.ok && c.behind == 1);  // 新しい版が 1 つ

        std::ofstream(fs::path(mine) / "a.txt") << "mine\n";  // 保存していない変更
        CHECK(!pullUpdate(mine, log));
        CHECK(checkForUpdate(mine).behind == 1);  // 何も変わっていない
        CHECK(runCommand(g(mine) + "checkout -q -- a.txt", log));
        std::ofstream(fs::path(mine) / "new.txt") << "x\n";  // git に入れていないファイルは邪魔しない
        CHECK(pullUpdate(mine, log));
        c = checkForUpdate(mine);
        CHECK(c.ok && c.behind == 0);
        std::ifstream in(fs::path(mine) / "a.txt");
        std::string line;
        std::getline(in, line);
        CHECK(line == "2");

        std::ofstream(fs::path(other) / "a.txt") << "3\n";  // 手元にしかないコミットと、元の新しいコミットが分かれた
        CHECK(runCommand(g(other) + "commit -q -am three && " + g(other) + "push -q origin main", log));
        std::ofstream(fs::path(mine) / "b.txt") << "local\n";
        CHECK(runCommand(g(mine) + "add b.txt && " + g(mine) + "commit -q -m local", log));
        CHECK(!pullUpdate(mine, log));
        CHECK(captureCommand(g(mine) + "log -1 --format=%s") == "local");  // 手元はそのまま

        CHECK(!checkForUpdate((root / "not_git").string()).ok);  // git で管理されていないフォルダ
        removeQuietly(root);
    }
    // 別のプログラムとして動く頭脳（Python のお手本 examples/brain_python）。Python が無い PC では飛ばす
    if (!captureCommand("python3 --version").empty()) {
        const std::string py = RCJ_EXAMPLES_DIR "/brain_python/brain.py";
        {   // 名前は役割ごと、台ごとに別のプログラムが動く
            auto a = makePluginBrain(py, 0, false, World().defaultShape());
            auto d = makePluginBrain(py, 0, true, World().defaultShape());
            CHECK(a && d);
            if (a && d) {
                CHECK(std::string(a->name()) == "Python Attacker");
                CHECK(std::string(d->name()) == "Python Defender");
            }
        }
        {   // アタッカー: C++ のお手本と同じく、斜め前のボールを取りに行って入れる
            World w;
            w.p.out_of_bounds_rule = false;
            w.addRobot(0, {-0.20, 0}, makePluginBrain(py, 0, false, w.defaultShape()), "A0");
            w.kickoff();
            w.ball.pos = {0.3, 0.2};
            run(w, 6.0);
            CHECK(w.score[0] >= 1 && w.score[1] == 0);
            CHECK(w.robots[0].ctrl && w.robots[0].ctrl->debugState() >= 0);
        }
        {   // 「run: コマンド」でも動き、3 輪の形も届く（設定ファイルのフォルダで動かす）
            RobotShape three = World().defaultShape();
            three.wheel_angle_deg = {60, 180, 300};
            auto c = makePluginBrain("run: python3 -u brain.py", 0, false, three, nullptr, RCJ_EXAMPLES_DIR "/brain_python");
            CHECK(c != nullptr);
            if (c) {
                SensorData s;
                s.wheel_count = 3;
                s.ball_found = true;
                s.ball_angle = 0;
                s.ball_strength = 30;
                Command cmd = c->update(s);
                CHECK(cmd.motor[0] != 0 && cmd.motor[3] == 0);  // 3 輪ぶんだけ返ってくる
            }
        }
        {   // 返事をしないプログラムは nullptr になり、お手本に切り替わる
            CHECK(!makePluginBrain("run: python3 -c \"import sys; sys.stdin.readline()\"", 0, false, World().defaultShape()));
        }
        TeamBrain t;
        std::string err;
        CHECK(loadTeamFile(RCJ_EXAMPLES_DIR "/teams/python.team", t, err) && t.kind == Brain::Plugin && isProcessBrain(t.plugin[0]));
    } else {
        std::printf("(python3 not found: skipping the Python brain tests)\n");
    }
    // 差し込んだ頭脳（include/rcj_brain.h）のつなぎ込みの確認。お手本の examples/brain を使う
    {
        RobotShape p = World().defaultShape();
        {   // 役割は台ごとに伝わり、名前も役割を伝えてから読む（同じファイルを 2 台に載せても混ざらない）
            auto a = makePluginBrain(RCJ_EXAMPLE_BRAIN, 0, false, p);
            auto d = makePluginBrain(RCJ_EXAMPLE_BRAIN, 0, true, p);
            CHECK(a && d);
            if (a && d) {
                CHECK(std::string(a->name()) == "Example Attacker");
                CHECK(std::string(d->name()) == "Example Defender");
            }
        }
        {   // アタッカー: 斜め前のボールを取りに行き、相手ゴールへ入れる
            World w;
            w.p.out_of_bounds_rule = false;
            w.addRobot(0, {-0.20, 0}, makePluginBrain(RCJ_EXAMPLE_BRAIN, 0, false, w.defaultShape()), "A0");
            w.kickoff();
            w.ball.pos = {0.3, 0.2};
            run(w, 6.0);
            CHECK(w.score[0] >= 1 && w.score[1] == 0);
            CHECK(w.robots[0].ctrl && w.robots[0].ctrl->debugState() >= 0);  // 頭脳が付けた状態の番号が届いている
        }
        {   // ディフェンス（黄）: 自ゴールの前に立ち、ボールのある側へ寄る
            World w;
            w.p.out_of_bounds_rule = false;
            w.addRobot(1, {0.30, 0}, makePluginBrain(RCJ_EXAMPLE_BRAIN, 1, true, w.defaultShape()), "D1");
            w.kickoff();
            w.ball.pos = {0.0, -0.4};
            w.ball_fixed = true;
            run(w, 3.0);
            CHECK(w.robots[0].pos.x > 0.65 && w.robots[0].pos.x < 0.85);
            CHECK(w.robots[0].pos.y < -0.08);
        }
        {   // 読み込めないときは nullptr になり、チームの設定ではお手本に切り替わる
            CHECK(!makePluginBrain("no/such/brain.dylib", 0, false, p));
            TeamBrain tb(Brain::Plugin);
            tb.plugin[0] = "no/such/brain.dylib";
            CHECK(std::string(makeAttacker(tb, 0)->name()) == "SimpleAttacker");
        }
    }
    {   // 機体ごとの最高速: 同じ指令でも、設定した機体だけ速さが変わる
        World w;
        w.ball.pos = {0, 0.8};
        Command go = omniDrive(0, 255, 0);
        w.addRobot(0, {-0.9, 0.3}, std::make_unique<FnController>([go](const SensorData&) { return go; }), "FAST");
        w.addRobot(0, {-0.9, -0.3}, std::make_unique<FnController>([go](const SensorData&) { return go; }), "SLOW");
        w.robots[1].max_wheel_speed = 1.0;
        run(w, 0.6);
        CHECK(std::fabs(w.robots[0].vel.len() - w.p.max_wheel_speed) < 0.05);
        CHECK(std::fabs(w.robots[1].vel.len() - 1.0) < 0.05);
    }
    {   // 機体ごとの加速: 上限を小さくした機体は、同じ指令でも立ち上がりが遅い
        World w;
        w.ball.pos = {0, 0.8};
        Command go = omniDrive(0, 255, 0);
        w.addRobot(0, {-0.9, 0.3}, std::make_unique<FnController>([go](const SensorData&) { return go; }), "SHARP");
        w.addRobot(0, {-0.9, -0.3}, std::make_unique<FnController>([go](const SensorData&) { return go; }), "SOFT");
        w.robots[1].max_accel = 2.0;
        run(w, 0.25);
        CHECK(std::fabs(w.robots[1].vel.len() - 2.0 * 0.25) < 0.02);  // 2 m/s² で 0.25 秒 = 0.5 m/s
        CHECK(w.robots[0].vel.len() > 0.9);                          // 既定（4 m/s²）なら倍の速さ
    }
    {   // ドリブラーの引き留める力の上限: 弱ければ、急に横へ動いたときにボールが外れる。上限なし（0）と十分に強いときは外れない
        auto keeps = [](double limit) {
            Command c = omniDrive(90, 200, 0);  // 真横（右）へ全力に近い加速
            c.dribble = true;
            World w = single(0, {0, 0.5}, c);
            w.robots[0].dribble_accel = limit;
            w.ball.pos = {w.p.robot_radius + w.p.ball_radius + 0.002, 0.5};
            run(w, 0.4);
            return w.isCaught(w.robots[0]);
        };
        CHECK(keeps(0));
        CHECK(keeps(100));
        CHECK(!keeps(1));
    }
    {   // 設定ファイルのドリブラーの力（dribble_accel_mps2）: 読んで、書き出して、もう一度読んでも同じ値。試合の機体にも届く
        const std::string path = (std::filesystem::temp_directory_path() / "rcj_dribble.team").string();
        std::ofstream(path) << "[attacker]\ndribble_accel_mps2 = 10\n";
        TeamBrain a, b;
        std::string err;
        CHECK(loadTeamFile(path, a, err) && a.robot[0].dribble_accel == 10 && a.robot[1].dribble_accel == 0);
        a.robot[0].dribble_accel = 10;
        CHECK(exportTeamFile(path, a, err) && loadTeamFile(path, b, err) && b.robot[0].dribble_accel == 10 && b.robot[1].dribble_accel == 0);
        World w;
        setupMatch(w, 2, 2, a, TeamBrain{});
        CHECK(w.robots[0].dribble_accel == 10 && w.robots[1].dribble_accel == 0);
        std::ofstream(path) << "dribble_accel_mps2 = 900\n";
        CHECK(!loadTeamFile(path, b, err) && err.find("dribble_accel_mps2 は") != std::string::npos);  // 大きすぎる
        removeQuietly(path);
    }
    {   // カメラの遅れ: カメラに映ったゴールとボールは、決めた時間だけ前の様子が届く。コンパスは遅れない
        struct Seen { SensorData before, after; };
        auto turnAt = [](double delay) {  // 0.1 秒たった所で急に 10 度右を向き、その 20 ms 後と 60 ms 後に見えたもの
            World w = single(0, {0, 0}, Command{});
            w.ball.pos = {0.4, 0};
            w.robots[0].cam_delay = delay;
            run(w, 0.1);
            w.robots[0].theta -= deg2rad(10);
            run(w, 0.02);
            Seen s;
            s.before = w.robots[0].last_sensor;
            run(w, 0.04);
            s.after = w.robots[0].last_sensor;
            return s;
        };
        Seen now = turnAt(0), late = turnAt(0.04);
        for (const SensorData& s : {now.before, now.after, late.after})  // 遅れなし、または遅れの時間が過ぎたあと: 左 10 度に見える
            CHECK(std::fabs(s.front_goal_angle + 10) < 1 && std::fabs(s.cam_ball_angle + 10) < 1 && std::fabs(s.opp_goal_angle - 350) < 1);
        CHECK(std::fabs(late.before.front_goal_angle) < 1);  // まだ、向きを変える前の正面のまま
        CHECK(std::fabs(late.before.cam_ball_angle) < 1);
        CHECK(std::fabs(wrap180(late.before.opp_goal_angle)) < 1);
        CHECK(std::fabs(late.before.heading_deg - 10) < 3);
    }
    {   // 設定ファイルのカメラの遅れ（cam_delay_ms）: 読んで、書き出して、もう一度読んでも同じ値。試合の機体にも届く
        const std::string path = (std::filesystem::temp_directory_path() / "rcj_cam_delay.team").string();
        std::ofstream(path) << "[attacker]\ncam_delay_ms = 30\n";
        TeamBrain a, b;
        std::string err;
        CHECK(loadTeamFile(path, a, err) && std::fabs(a.robot[0].cam_delay - 0.03) < 1e-9 && a.robot[1].cam_delay == 0);
        a.robot[0].cam_delay = 0.03;
        CHECK(exportTeamFile(path, a, err) && loadTeamFile(path, b, err) && std::fabs(b.robot[0].cam_delay - 0.03) < 1e-9);
        World w;
        setupMatch(w, 2, 2, a, TeamBrain{});
        CHECK(std::fabs(w.robots[0].cam_delay - 0.03) < 1e-9 && w.robots[1].cam_delay == 0);
        std::ofstream(path) << "cam_delay_ms = 900\n";
        CHECK(!loadTeamFile(path, b, err) && err.find("cam_delay_ms は") != std::string::npos);  // 長すぎる
        removeQuietly(path);
    }
    {   // 設定ファイルのブレーキ（brake_mps2）: 読んで、書き出して、もう一度読んでも同じ値。試合の機体にも届く
        const std::string path = (std::filesystem::temp_directory_path() / "rcj_sim_brake.team").string();
        std::ofstream(path) << "accel_mps2 = 4\n[attacker]\nbrake_mps2 = 6\n";
        TeamBrain a, b;
        std::string err;
        CHECK(loadTeamFile(path, a, err) && a.robot[0].max_brake == 6 && a.robot[1].max_brake == 0);
        a.robot[0].max_brake = 6;
        CHECK(exportTeamFile(path, a, err) && loadTeamFile(path, b, err) && b.robot[0].max_brake == 6 && b.robot[1].max_brake == 0);
        World w;
        setupMatch(w, 2, 2, a);
        CHECK(w.robots[0].max_brake == 6 && w.robots[1].max_brake == 0);
        std::ofstream(path) << "brake_mps2 = 0.1\n";
        CHECK(!loadTeamFile(path, b, err) && err.find("brake_mps2 は") != std::string::npos);  // 弱すぎる
        removeQuietly(path);
    }
    {   // 機体ごとのブレーキ: 強くした機体は早く止まる。立ち上がりの速さは変わらない。書かなければ加速と同じ強さで止まる
        auto speedAfter = [](double brake, double v0, double motor) {  // 0.1 秒後の前向きの速さ
            World w = single(0, {0, 0}, omniDrive(0, motor, 0));
            w.ball.pos = {0, 0.8};
            w.robots[0].max_accel = 4.0;
            w.robots[0].max_brake = brake;
            w.robots[0].vel = {v0, 0};
            run(w, 0.1);
            return w.robots[0].vel.x;
        };
        CHECK(std::fabs(speedAfter(0, 1.5, -255) - (1.5 - 4.0 * 0.1)) < 0.02);    // 書かない: 4 m/s² で減速
        CHECK(std::fabs(speedAfter(8.0, 1.5, -255) - (1.5 - 8.0 * 0.1)) < 0.02);  // 8 m/s² で減速
        CHECK(std::fabs(speedAfter(8.0, 0.0, 255) - 4.0 * 0.1) < 0.02);           // 加速は 4 m/s² のまま
    }
    {   // 既定の加速の上限は 0.4G くらい（オムニの車輪は床を強く蹴れない）: 0.25 秒で約 1 m/s
        World w;
        w.ball.pos = {0, 0.8};
        Command go = omniDrive(0, 255, 0);
        w.addRobot(0, {-0.9, 0}, std::make_unique<FnController>([go](const SensorData&) { return go; }), "T");
        run(w, 0.25);
        CHECK(std::fabs(w.robots[0].vel.len() - 0.4 * 9.81 * 0.25) < 0.05);
    }
    {   // 機体ごとのキック: 設定した機体だけ、蹴ったボールの速さが変わる
        for (double kickSpeed : {0.0, 2.5}) {  // 0 = 既定値を使う
            Command kick;
            kick.kick = true;
            World w = single(0, {0, 0}, kick);
            w.robots[0].kick_speed = kickSpeed;
            w.ball.pos = {w.p.robot_radius + w.p.ball_radius + 0.002, 0};
            run(w, 0.002);
            double expected = kickSpeed > 0 ? kickSpeed : w.p.kick_speed;
            CHECK(std::fabs(w.ball.vel.x - expected) < 0.05);
        }
    }
    {   // カメラに映るゴール: 正面なら全部映り、手前のロボットの陰は抜け、真ん中をふさがれると見えない
        World w;
        w.addRobot(0, {0.40, 0.0}, nullptr, "C");  // 相手ゴール（+x）を向いている
        Robot& r = w.robots[0];
        r.theta = 0;
        double lx = w.field.line_len / 2;
        SensorData s = w.sense(r);
        double full = 2 * rad2deg(std::atan2(w.field.goal_w / 2, lx - 0.40));
        CHECK(s.front_goal_seen && std::fabs(s.front_goal_angle) < 0.5);
        CHECK(std::fabs(s.front_goal_width_deg - std::min(full, w.p.front_cam_fov_deg)) < 0.5);
        CHECK(s.back_goal_seen && std::fabs(s.back_goal_angle - 180) < 0.5);  // 自ゴールは真後ろ（後ろカメラの視野の中）
        r.theta = kPi / 2;  // 横を向くと、どちらのカメラにも映らない
        s = w.sense(r);
        CHECK(!s.front_goal_seen && !s.back_goal_seen);
    }
    {   // 相手が真ん前にいるとゴールは映らない。端に寄ると、映った部分の中心がずれる
        World w;
        w.addRobot(0, {0.40, 0.0}, nullptr, "C");
        w.addRobot(1, {0.65, 0.0}, nullptr, "B");  // 正面 25cm
        w.robots[0].theta = 0;
        CHECK(!w.sense(w.robots[0]).front_goal_seen);
        w.robots[1].pos = {0.65, 0.18};  // 左にずらす（+y = 左）
        SensorData s = w.sense(w.robots[0]);
        CHECK(s.front_goal_seen && s.front_goal_angle > 1.0);  // 右側（プラス）だけが映る
        w.robots[1].held = true;                               // 持ち上げると隠さない
        CHECK(std::fabs(w.sense(w.robots[0]).front_goal_angle) < 0.5);
    }
    {   // 既定値は開発者が画面で合わせた値（2026-10-12）
        Params p;
        CHECK(p.max_wheel_speed == 1.9 && p.kick_speed == 1.6 && p.ball_friction == 1.5);
    }
    {   // 2 対 2 を 60 秒: 数値が壊れず、全員フィールド内にいる
        World w(3);
        setupTwoVsTwo(w);
        run(w, 60.0);
        bool ok = std::isfinite(w.ball.pos.x) && std::isfinite(w.ball.pos.y);
        for (const Robot& r : w.robots) {
            ok = ok && std::isfinite(r.pos.x) && std::isfinite(r.theta);
            ok = ok && std::fabs(r.pos.x) <= w.field.total_len / 2 && std::fabs(r.pos.y) <= w.field.total_wid / 2;
        }
        CHECK(ok);
    }

    {   // 重さの違うロボット同士が正面から押し合っても、重さの差で押し勝つぶんは小さい
        // （ぶつかったときは、重さよりモーターのトルクと車輪の踏ん張りが効くため）
        auto shove = [](double massBlue, double massYellow) {
            World w;
            w.ball.pos = {0.0, 0.8};  // 邪魔にならない場所
            w.p.out_of_bounds_rule = false;
            const double R = w.p.robot_radius;
            auto forward = [] { return std::make_unique<FnController>([](const SensorData&) { return omniDrive(0, 150, 0); }); };
            w.addRobot(0, {-R - 0.001, 0}, forward(), "B").shape.mass = massBlue;   // 右（+x）を向いている
            w.addRobot(1, {R + 0.001, 0}, forward(), "Y").shape.mass = massYellow;  // 左（-x）を向いている
            run(w, 2.0);
            return (w.robots[0].pos.x + w.robots[1].pos.x) / 2;  // 押し合っている所（+ なら青が押し勝った）
        };
        CHECK(std::fabs(shove(1.4, 1.4)) < 0.005);  // 同じ重さなら、その場で押し合う
        double heavyWins = shove(1.5, 1.0);         // ルールの上限に近い重さと、軽めのロボット
        std::printf("押し合い（1.5kg 対 1.0kg、2 秒）: 重いほうが %.1f cm 押し込んだ\n", heavyWins * 100);
        CHECK(heavyWins >= 0);     // 重いほうが少しは押し勝つ
        CHECK(heavyWins < 0.05);   // ただし 2 秒で 5cm 未満（重さだけで一方的に押し込まない）
    }

    {   // プッシング: ペナルティエリアにかかった守備ロボットへ、ボールごと押し込むとボールが中立点へ移される
        auto setup = [](World& w) {
            const double R = w.p.robot_radius, rb = w.p.ball_radius;
            double dx = w.field.line_len / 2 - 0.30;  // エリアの前のふちに一部かかる位置
            w.addRobot(0, {dx - 2 * R - 2 * rb - 0.002, 0}, std::make_unique<FnController>([](const SensorData&) { return omniDrive(0, 150, 0); }), "PUSH");
            w.addRobot(1, {dx, 0}, std::make_unique<FnController>([](const SensorData&) { return Command{}; }), "DEF");
            w.ball.pos = {dx - R - rb - 0.001, 0};
            w.p.auto_lack_of_progress = false;
            w.p.pushing_call_time = 0.3;  // 押し込まれてボールがこぼれる前に取る
        };
        World w;
        setup(w);
        CHECK(w.partlyInPenaltyArea(w.robots[1]) && !w.fullyInPenaltyArea(w.robots[1]));
        CHECK(!w.partlyInPenaltyArea(w.robots[0]));
        run(w, 2.0);
        CHECK(w.pushing_calls >= 1);
        bool calledPushing = false;  // 押し込まれた守備ロボットには pushed out も出るので、記録の中から探す
        for (const RefEvent& e : w.ref_log) calledPushing = calledPushing || e.kind == RefEvent::Pushing;
        CHECK(calledPushing);
        CHECK(w.robots[1].onField());  // 押し込まれた守備ロボットは退場にならない
        CHECK(w.ball.pos.x < 0);  // 一番遠い中立点（反対側）へ移された

        // プッシングの直後に入ったゴールは認めない
        World g;
        setup(g);
        g.p.pushing_call_time = 10;  // 判定より先にゴールさせる
        run(g, 0.3);
        CHECK(g.pushing_calls == 0);
        g.ball.pos = {g.field.line_len / 2 + 0.03, 0};
        run(g, 0.002);
        CHECK(g.score[0] == 0 && g.pushing_calls == 1 && std::strcmp(g.last_call, "pushing (no goal)") == 0);

        // ルールを切れば取らない
        World off;
        setup(off);
        off.p.pushing_rule = false;
        run(off, 2.0);
        CHECK(off.pushing_calls == 0);
    }
    {   // マルチプルディフェンス: 同じチームの 2 台がエリアにかかると、ボールから遠いほうが中立点へ移される
        auto setup = [](World& w) {
            double x = -w.field.line_len / 2 + 0.30;
            for (double y : {0.15, -0.15})
                w.addRobot(0, {x, y}, std::make_unique<FnController>([](const SensorData&) { return Command{}; }), "D");
            w.ball.pos = {0, 0.3};
            w.p.auto_lack_of_progress = false;
        };
        World w;
        setup(w);
        Vec2 near = w.robots[0].pos;
        run(w, 0.5);
        CHECK(w.multiple_defense_calls == 1);
        CHECK((w.robots[0].pos - near).len() < 1e-6);  // ボールに近いほうは動かされない
        CHECK(std::fabs(std::fabs(w.robots[1].pos.x) - w.field.neutralX()) < 1e-9 && w.robots[1].pos.y < 0);
        CHECK(w.robots[1].onField() && w.robots[1].penalties == 0);  // 退場ではない
        // 審判ログに残っている
        CHECK(w.ref_log.size() == 1 && w.ref_log[0].kind == RefEvent::MultipleDefense && w.ref_log[0].label == "D" && w.ref_log[0].time > 0.29);

        World off;
        setup(off);
        off.p.multiple_defense_rule = false;
        run(off, 0.5);
        CHECK(off.multiple_defense_calls == 0);

        // 取るまでの秒数は変えられる。続けてその時間たつまでは取らず、途中で 1 台が離れたら最初から数え直す
        World slow;
        setup(slow);
        slow.p.multiple_defense_call_time = 2.0;
        run(slow, 1.9);
        CHECK(slow.multiple_defense_calls == 0);
        const Vec2 spot = slow.robots[1].pos;
        slow.robots[1].pos = {0, -0.5};  // いったんエリアの外へ
        run(slow, 0.1);
        slow.robots[1].pos = spot;
        run(slow, 1.9);
        CHECK(slow.multiple_defense_calls == 0);
        run(slow, 0.2);
        CHECK(slow.multiple_defense_calls == 1);
    }

    {   // 行動ログ: ボールの保持・キック・ラインの変わり目が記録される
        World w;
        w.p.auto_lack_of_progress = false;
        bool kick = false;
        w.addRobot(0, {0, 0}, std::make_unique<FnController>([&kick](const SensorData&) {
            Command c;
            c.kick = kick;
            return c;
        }), "A0");
        w.ball.pos = {0.5, 0.5};
        run(w, 0.3);
        CHECK(w.robot_log.empty());  // 何も変わっていなければ何も残らない
        w.ball.pos = {w.p.robot_radius + w.p.ball_radius + 0.002, 0};
        w.ball.vel = {0, 0};
        run(w, 0.3);
        CHECK(w.robot_log.size() == 1 && w.robot_log[0].kind == RobotEvent::Catch && w.robot_log[0].label == "A0");
        kick = true;
        run(w, 0.5);
        CHECK(w.robot_log.size() == 3 && w.robot_log[1].kind == RobotEvent::Kick && w.robot_log[2].kind == RobotEvent::Release);
        // 一瞬だけの変化（ちらつき）は記録しない
        size_t before = w.robot_log.size();
        kick = false;
        w.robots[0].pos = {w.field.line_len / 2 - 0.085, 0.6};  // ラインセンサーが白線にかかる位置
        run(w, 0.02);
        w.robots[0].pos = {0, 0.6};
        run(w, 0.3);
        CHECK(w.robot_log.size() == before);
        w.robots[0].pos = {w.field.line_len / 2 - 0.085, 0.6};
        run(w, 0.3);
        CHECK(w.robot_log.size() == before + 1 && w.robot_log.back().kind == RobotEvent::LineOn);
    }

    {   // 練習: 黄も 1 台なら役割を選べる（アタッカー 対 ディフェンスの 1 対 1）
        World w;
        setupPractice(w, false, 1, 1, Brain::Sample, Brain::Sample, true);
        CHECK(w.robots.size() == 2 && w.robots[0].label == "A0" && w.robots[1].label == "D1");
        CHECK(w.robots[1].pos.x > 0.5 && std::fabs(w.ball.pos.x) < 1e-9);  // 黄のディフェンスは自ゴール前、ボールは中央
        World v;
        setupPractice(v, true, 1, 1, Brain::Sample, Brain::Sample, false);
        CHECK(v.robots[0].label == "D0" && v.robots[1].label == "A1");
        run(v, 3.0);
        CHECK(v.score[0] == 0 && v.score[1] == 0 && v.robots[0].penalties == 0);  // 審判なし
    }
    {   // 摩擦なしモード: ロボットに触れるまではボールが減速せず、触れたあとは普通に減速する
        World w;
        w.p.auto_lack_of_progress = false;
        w.ball_frictionless = true;
        w.ball_free = true;
        w.ball.pos = {-0.6, 0.0};
        w.ball.vel = {0.5, 0.0};
        w.addRobot(0, {0.5, 0.0}, std::make_unique<FnController>([](const SensorData&) { return Command{}; }), "T");
        run(w, 1.0);
        CHECK(std::fabs(w.ball.vel.len() - 0.5) < 1e-6 && w.ball_free);  // 1 秒たっても速さが変わらない
        run(w, 2.0);
        CHECK(!w.ball_free);                                             // ロボットに当たった
        run(w, 2.0);
        CHECK(w.ball.vel.len() < 1e-6);                                  // そのあとは減速して止まる
        World off;
        off.ball.pos = {-0.6, 0.0};
        off.ball.vel = {0.5, 0.0};
        off.ball_free = true;  // モードが切なら ball_free があっても普通に減速する
        run(off, 0.2);
        CHECK(off.ball.vel.len() < 0.5 - 0.2);
    }

    {   // かき込み口: 少し横にずれたボールを押して進むと、口なしは横へ逃げ、口ありは前へ進む間ずっと運べる
        auto carry = [](bool pocket, double turn) {
            World w;
            w.p.out_of_bounds_rule = false;
            Robot& r = w.addRobot(0, {-0.6, 0}, std::make_unique<FnController>([turn](const SensorData& s) {
                                      Command c = omniDrive(s, 0, 120, 0);
                                      for (int i = 0; i < s.wheel_count; i++) c.motor[i] += turn;
                                      return c;
                                  }), "T");
            if (pocket) {
                r.shape.pocket_width = 0.05;
                r.shape.pocket_depth = 0.015;
            }
            w.ball.pos = {-0.6 + r.shape.ballSeat(w.p.ball_radius) + 0.003, 0.004};
            double caught = 0;
            for (int i = 0; i < 1000; i++) {
                w.step(kDt);
                caught += w.isCaught(w.robots[0]) ? kDt : 0;
            }
            return caught;
        };
        CHECK(carry(false, 0) < 0.9);
        CHECK(carry(true, 0) > 0.99);
        CHECK(carry(true, 30) > 0.99);  // ゆっくり曲がっても外れない
        CHECK(carry(true, 80) < 0.5);   // 速く回ると、口の外へ押し出されて外れる
        // 口の奥にあるボールは、外周より中心に近い
        RobotShape sh;
        sh.pocket_width = 0.05;
        sh.pocket_depth = 0.015;
        CHECK(std::fabs(sh.ballSeat(0.021) - (0.11 - 0.015 + 0.021)) < 0.001);
        sh.pocket_width = 0.02;  // ボールより狭い口は、角で止まる
        CHECK(sh.ballSeat(0.021) > 0.11 - 0.015 + 0.021 + 0.005 && sh.ballSeat(0.021) < 0.11 + 0.021);
    }
    {   // 床のグリップ: 小さいと急に動き出せず、向きを変えると外へ流れる。0 と 1.0 は（加速の上限 4 m/s² のほうが先に効くので）同じ
        auto drive = [](double grip, Vec2& end, int& slipMs) {
            World w;
            w.p.out_of_bounds_rule = false;
            Robot& r = w.addRobot(0, {-0.5, 0}, std::make_unique<FnController>([&w](const SensorData& s) {
                                      return omniDrive(s, w.time < 0.4 ? 0 : 90, 255, 0);
                                  }), "T");
            r.shape.grip = grip;
            slipMs = 0;
            for (int i = 0; i < 800; i++) {
                w.step(kDt);
                slipMs += w.robots[0].slipping;
            }
            end = w.robots[0].pos;
        };
        Vec2 a, b, c;
        int sa, sb, sc;
        drive(0, a, sa);
        drive(1.0, b, sb);
        drive(0.25, c, sc);
        CHECK((a - b).len() < 1e-9 && sa == 0 && sb == 0);
        CHECK(sc > 100);
        CHECK(c.y > a.y + 0.1);  // 右（-y）へ曲がりきれない
        TeamBrain t;
        std::string err;
        CHECK(loadTeamFile(RCJ_EXAMPLES_DIR "/teams/pocket.team", t, err));
        CHECK(t.robot[1].custom_shape && t.robot[1].shape.hasPocket() && std::fabs(t.robot[1].shape.grip - 0.3) < 1e-9);
        std::string path = (std::filesystem::temp_directory_path() / "rcj_pocket_test.team").string();
        CHECK(saveTeamFile(path, t, err));
        TeamBrain back;
        CHECK(loadTeamFile(path, back, err) && std::fabs(back.robot[0].shape.pocket_depth - 0.015) < 1e-9 &&
              std::fabs(back.robot[0].shape.grip - 0.3) < 1e-9);
        removeQuietly(path);
    }

    if (failures == 0) std::printf("all tests passed\n");
    return failures == 0 ? 0 : 1;
}
