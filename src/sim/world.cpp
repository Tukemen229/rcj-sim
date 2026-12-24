#include "world.h"

#include <algorithm>
#include <cmath>
#include <cstring>

namespace rcj {

namespace {

Vec2 front(double theta) { return {std::cos(theta), std::sin(theta)}; }
Vec2 right(double theta) { return {std::sin(theta), -std::cos(theta)}; }

// 3 元の連立方程式 m x = rhs を解く。決まらない未知数（車輪がすべて同じ向きなど）は 0 にする
void solve3(double m[3][3], double rhs[3], double x[3]) {
    double a[3][4];
    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 3; j++) a[i][j] = m[i][j];
        a[i][3] = rhs[i];
    }
    int pivotCol[3] = {-1, -1, -1};
    int row = 0;
    for (int col = 0; col < 3 && row < 3; col++) {
        int best = row;
        for (int i = row + 1; i < 3; i++)
            if (std::fabs(a[i][col]) > std::fabs(a[best][col])) best = i;
        if (std::fabs(a[best][col]) < 1e-12) continue;
        for (int j = 0; j < 4; j++) std::swap(a[row][j], a[best][j]);
        for (int i = 0; i < 3; i++) {
            if (i == row) continue;
            double k = a[i][col] / a[row][col];
            for (int j = 0; j < 4; j++) a[i][j] -= k * a[row][j];
        }
        pivotCol[row++] = col;
    }
    x[0] = x[1] = x[2] = 0;
    for (int i = 0; i < row; i++) x[pivotCol[i]] = a[i][3] / a[i][pivotCol[i]];
}

// 円を線分の外へ押し出し、線分に向かう速度を跳ね返す
void circleVsSegment(Vec2& pos, Vec2& vel, double radius, const Segment& s, double restitution) {
    Vec2 d = pos - closestOnSegment(pos, s);
    double dist = d.len();
    if (dist >= radius || dist < 1e-9) return;
    Vec2 n = d / dist;
    pos += n * (radius - dist);
    double vn = vel.dot(n);
    if (vn < 0) vel -= n * ((1 + restitution) * vn);
}

// 2 つの円を重ならない位置へ離し、ぶつかる向きの速度をやり取りする
// friction: こすれる向き（接線）の摩擦係数。ぶつかる向きの力積に比例して、横にずれる速さの差を減らす（逆向きにはしない）
void circleVsCircle(Vec2& pa, Vec2& va, double ra, double ma,
                    Vec2& pb, Vec2& vb, double rb, double mb, double restitution, double friction = 0) {
    Vec2 d = pb - pa;
    double dist = d.len();
    double overlap = ra + rb - dist;
    if (overlap <= 0 || dist < 1e-9) return;
    Vec2 n = d / dist;
    double wa = mb / (ma + mb), wb = ma / (ma + mb);  // 軽いほうが大きく動く
    pa -= n * (overlap * wa);
    pb += n * (overlap * wb);
    double vn = (vb - va).dot(n);
    if (vn < 0) {
        double j = -(1 + restitution) * vn;
        Vec2 vt = (vb - va) - n * vn;  // 横にずれる速さの差
        va -= n * (j * wa);
        vb += n * (j * wb);
        double st = vt.len();
        if (friction > 0 && st > 1e-9) {
            double jt = std::min(friction * j, st);
            Vec2 t = vt / st;
            va += t * (jt * wa);
            vb -= t * (jt * wb);
        }
    }
}

}  // namespace

World::World(unsigned seed) : rng_(seed) { buildField(); }

void World::buildField() {
    walls.clear();
    lines.clear();
    const double wx = field.total_len / 2, wy = field.total_wid / 2;
    const double lx = field.line_len / 2, ly = field.line_wid / 2;
    const double gy = field.goal_w / 2, gd = field.goal_d;
    const double py = field.pen_width / 2, pd = field.pen_depth;

    // 外周の壁
    walls.push_back({{-wx, -wy}, {wx, -wy}});
    walls.push_back({{wx, -wy}, {wx, wy}});
    walls.push_back({{wx, wy}, {-wx, wy}});
    walls.push_back({{-wx, wy}, {-wx, -wy}});

    // 白線の長方形。lx・ly は白線の外側のふちなので、線の中心は太さの半分だけ内側
    const double cx = lx - field.line_thick / 2, cy = ly - field.line_thick / 2;
    lines.push_back({{-cx, -cy}, {cx, -cy}});
    lines.push_back({{cx, -cy}, {cx, cy}});
    lines.push_back({{cx, cy}, {-cx, cy}});
    lines.push_back({{-cx, cy}, {-cx, -cy}});

    for (double sgn : {-1.0, 1.0}) {
        // ゴールの箱（側面 2 枚と奥の 1 枚）。開口部は白線の位置
        walls.push_back({{sgn * lx, -gy}, {sgn * (lx + gd), -gy}});
        walls.push_back({{sgn * lx, gy}, {sgn * (lx + gd), gy}});
        walls.push_back({{sgn * (lx + gd), -gy}, {sgn * (lx + gd), gy}});
        // ペナルティエリア: 側線 → 丸い角 → 前の線 → 丸い角 → 側線
        const double r = field.pen_corner_r;
        std::vector<Vec2> pts;
        pts.push_back({cx, -py});  // 端は外周の白線の中心まで
        const int kArcSteps = 8;
        for (int k = 0; k <= kArcSteps; k++) {  // -y 側の角
            double a = deg2rad(-90.0 - 90.0 * k / kArcSteps);
            pts.push_back({lx - pd + r + r * std::cos(a), -py + r + r * std::sin(a)});
        }
        for (int k = 0; k <= kArcSteps; k++) {  // +y 側の角
            double a = deg2rad(180.0 - 90.0 * k / kArcSteps);
            pts.push_back({lx - pd + r + r * std::cos(a), py - r + r * std::sin(a)});
        }
        pts.push_back({cx, py});
        for (size_t k = 0; k + 1 < pts.size(); k++) {
            lines.push_back({{sgn * pts[k].x, pts[k].y}, {sgn * pts[k + 1].x, pts[k + 1].y}});
        }
    }
}

Robot& World::addRobot(int team, Vec2 pos, std::unique_ptr<Controller> ctrl, const std::string& label) {
    Robot r;
    r.team = team;
    r.label = label;
    r.pos = pos;
    r.theta = r.theta0 = (team == 0) ? 0.0 : kPi;
    r.ctrl = std::move(ctrl);
    r.shape = defaultShape();
    robots.push_back(std::move(r));
    home_.push_back(pos);
    return robots.back();
}

double RobotShape::distance(double fx, double ry) const {
    double r = std::hypot(fx, ry);
    if (!hasPocket()) return r - radius;
    // 口: 奥の壁（前 = radius - depth）から前へ続く、幅 pocket_width の溝を丸から切り取った形。
    // 外周（口のところは抜ける）・奥の壁・左右の壁のうち、いちばん近いものまでの距離
    const double hw = std::min(pocket_width / 2, radius * 0.95), x0 = radius - pocket_depth;
    const double xe = std::max(x0, std::sqrt(radius * radius - hw * hw));  // 横の壁が外周に出るところ
    auto seg = [&](double ax, double ay, double bx, double by) {
        double dx = bx - ax, dy = by - ay, l2 = dx * dx + dy * dy;
        double t = l2 > 0 ? std::clamp(((fx - ax) * dx + (ry - ay) * dy) / l2, 0.0, 1.0) : 0.0;
        return std::hypot(fx - ax - t * dx, ry - ay - t * dy);
    };
    double arc = std::fabs(std::atan2(std::fabs(ry), fx)) >= std::atan2(hw, xe) ? std::fabs(r - radius)
                                                                                : std::hypot(fx - xe, std::fabs(ry) - hw);
    double d = std::min({arc, seg(x0, -hw, x0, hw), seg(x0, -hw, xe, -hw), seg(x0, hw, xe, hw)});
    bool inside = r < radius && !(fx > x0 && std::fabs(ry) < hw);
    return inside ? -d : d;
}

double RobotShape::ballSeat(double b) const {
    if (!hasPocket()) return radius + b;
    // 正面の線の上を、外から奥へ、ボールが体に重なる手前まで進める（口がボールより狭ければ角で止まる）
    double x = radius + b;
    while (x > 0 && distance(x - 0.0005, 0) >= b) x -= 0.0005;
    return x;
}

RobotShape World::defaultShape() const {
    RobotShape sh;
    sh.radius = p.robot_radius;
    sh.mass = p.robot_mass;
    sh.wheel_dist = p.wheel_dist;
    sh.line_count = p.line_sensor_count;
    sh.line_ring_radius = p.line_ring_radius;
    sh.pocket_width = p.pocket_width;
    sh.pocket_depth = p.pocket_depth;
    sh.grip = p.grip;
    return sh;
}

void World::logEvent(RefEvent::Kind kind, const Robot* r, int team) {
    RefEvent e;
    e.time = time;
    e.kind = kind;
    e.team = r ? r->team : team;
    if (r) {
        e.label = r->label;
        e.reason = r->out_reason;
    }
    e.score[0] = score[0];
    e.score[1] = score[1];
    ref_log.push_back(e);
}

void World::kickoff() {
    resetToKickoff();
    restart_left_ = 0;
    logEvent(RefEvent::Kickoff);
}

void World::kickoff(int team) {
    resetToKickoff(team);
    restart_left_ = 0;  // 手でキックオフし直したら、すぐ動き出す
    logEvent(RefEvent::Kickoff, nullptr, team);
}

void World::placeBall(Vec2 at) {
    const double ix = field.total_len / 2 - p.ball_radius, iy = field.total_wid / 2 - p.ball_radius;
    ball.pos = {std::clamp(at.x, -ix, ix), std::clamp(at.y, -iy, iy)};
    ball.vel = {0, 0};
}

void World::refreshSensors() {
    for (Robot& r : robots) {
        if (!r.onField()) continue;
        r.last_sensor.line_count = std::min(r.shape.line_count, (int)r.last_sensor.line.size());
        for (int i = 0; i < r.last_sensor.line_count; i++) r.last_sensor.line[i] = onLine(lineSensorPos(r, i));
    }
}

// i 番目のロボットのキックオフの位置。キックオフしない側（中立なら両チーム）は、センターサークルにかからないよう自陣の奥へ下げる
Vec2 World::kickoffSpot(size_t i, int kicker) const {
    const Robot& r = robots[i];
    Vec2 pos = home_[i];
    const double need = field.center_circle_d / 2 + 0.01 + r.shape.radius;
    if (r.team != kicker && pos.len() < need) {
        const double sgn = pos.x < 0 ? -1.0 : 1.0;
        pos.x = sgn * std::sqrt(std::max(0.0, need * need - pos.y * pos.y));
    }
    return pos;
}

void World::resetToKickoff(int kicker) {
    for (size_t i = 0; i < robots.size(); i++) {
        Robot& r = robots[i];
        r.pos = home_[i];
        r.vel = {0, 0};
        r.theta = r.theta0;
        r.omega = 0;
        r.cmd = Command{};
        r.penalty_left = 0;  // キックオフになれば退場中のロボットも戻れる
        r.pos = kickoffSpot(i, kicker);
    }
    // 毎回まったく同じ展開にならないよう、ボールを少しだけずらす
    std::uniform_real_distribution<double> jitter(-p.kickoff_ball_jitter, p.kickoff_ball_jitter);
    ball.pos = {0, p.kickoff_ball_jitter > 0 ? jitter(rng_) : 0.0};
    ball.vel = {0, 0};
    progress_pos_ = ball.pos;
    progress_timer_ = 0;
    pushing_timer_ = 0;
    pushing_seen_time_ = -1e9;
}

std::vector<Vec2> World::neutralSpots() const {
    std::vector<Vec2> spots{{0, 0}};
    for (double sx : {-1.0, 1.0})
        for (double sy : {-1.0, 1.0}) spots.push_back({sx * field.neutralX(), sy * field.neutralY()});
    return spots;
}

bool World::spotFree(Vec2 spot) const {
    for (const Robot& r : robots) {
        if (r.active() && (r.pos - spot).len() < r.shape.radius + p.ball_radius) return false;
    }
    return true;
}

void World::awardGoal(int team) {
    score[team == 0 ? 0 : 1]++;
    resetToKickoff(team == 0 ? 1 : 0);  // 点を取られた側のキックオフ
    restart_left_ = p.goal_restart_wait;
    logEvent(RefEvent::Goal, nullptr, team == 0 ? 0 : 1);
}

// 進展なし（ルール 2.7）: ボールを、空いている一番近い中立点へ置き直す
void World::placeBallNeutral() {
    Vec2 best = ball.pos;
    double bestDist = 1e9;
    for (Vec2 spot : neutralSpots()) {
        double d = (spot - ball.pos).len();
        // いま居る中立点には置き直さない（同じ場所で固まったら別の点へ移す）
        if (d < 0.02 || !spotFree(spot) || d >= bestDist) continue;
        best = spot;
        bestDist = d;
    }
    ball.pos = best;
    ball.vel = {0, 0};
    progress_pos_ = ball.pos;
    progress_timer_ = 0;
    ball_resets++;
    logEvent(RefEvent::LackOfProgress);
}

// 自動審判: ボールが動かないまま時間がたったら進展なしを取る
void World::referee(double dt) {
    if ((ball.pos - progress_pos_).len() > p.no_progress_dist) {
        progress_pos_ = ball.pos;
        progress_timer_ = 0;
        return;
    }
    progress_timer_ += dt;
    if (p.auto_lack_of_progress && progress_timer_ >= p.no_progress_time) placeBallNeutral();
}

bool World::touchingWall(const Robot& r) const {
    const double eps = 0.001;
    return std::fabs(r.pos.x) >= field.total_len / 2 - r.shape.radius - eps ||
           std::fabs(r.pos.y) >= field.total_wid / 2 - r.shape.radius - eps;
}

// ロボットの円が、白線の外側のふちまで含めたペナルティエリアに丸ごと入っているか。
// 「エリアをロボットの半径ぶん内側へ縮めた形に中心が入っているか」で判定する。
bool World::fullyInPenaltyArea(const Robot& r) const {
    const double half = field.line_thick / 2, R = r.shape.radius;
    double depth = field.line_len / 2 - std::fabs(r.pos.x);  // ゴールラインからの距離
    double side = std::fabs(r.pos.y);
    double maxDepth = field.pen_depth + half - R;
    double maxSide = field.pen_width / 2 + half - R;
    if (depth > maxDepth || side > maxSide) return false;
    // 前側の丸い角
    double cornerR = field.pen_corner_r + half;
    double cx = field.pen_depth + half - cornerR, cy = field.pen_width / 2 + half - cornerR;
    if (depth > cx && side > cy) {
        double dx = depth - cx, dy = side - cy;
        return std::sqrt(dx * dx + dy * dy) <= cornerR - R;
    }
    return true;
}

// 近いほうのペナルティエリア（白線の外側のふちまで含む）のふちまでの距離。中にいればマイナス
double World::penaltyAreaDist(Vec2 pos) const {
    const double half = field.line_thick / 2;
    double depth = field.line_len / 2 - std::fabs(pos.x);
    double side = std::fabs(pos.y);
    double cornerR = field.pen_corner_r + half;
    double dx = depth - (field.pen_depth + half - cornerR), dy = side - (field.pen_width / 2 + half - cornerR);
    Vec2 q{std::max(dx, 0.0), std::max(dy, 0.0)};
    return q.len() + std::min(std::max(dx, dy), 0.0) - cornerR;
}

bool World::partlyInPenaltyArea(const Robot& r) const { return penaltyAreaDist(r.pos) < r.shape.radius; }

bool World::furthestFreeSpot(Vec2& out) const {
    double bestDist = -1;
    for (Vec2 spot : neutralSpots()) {
        double d = (spot - ball.pos).len();
        if (spotFree(spot) && d > bestDist) {
            out = spot;
            bestDist = d;
        }
    }
    return bestDist >= 0;
}

// プッシング（ルール 2.6）の条件: 敵どうしのロボットが触れ合い、少なくとも一方がペナルティエリアに
// 一部でも入っていて、少なくとも一方がボールに触れている。
// シミュレーターのロボットは捕球部のくぼみが無い円なので、ボールを間にはさんで押し合っているときも
// 「触れ合っている」に含める（場外の pushed out と同じ扱い）
bool World::pushingNow() const {
    auto touchesBall = [&](const Robot& r) { return (ball.pos - r.pos).len() < r.shape.radius + p.ball_radius + p.touch_gap; };
    for (size_t i = 0; i < robots.size(); i++) {
        for (size_t j = i + 1; j < robots.size(); j++) {
            const Robot &a = robots[i], &b = robots[j];
            if (!a.active() || !b.active() || a.team == b.team) continue;
            if (!partlyInPenaltyArea(a) && !partlyInPenaltyArea(b)) continue;
            bool bodies = (a.pos - b.pos).len() < a.shape.radius + b.shape.radius + p.touch_gap;
            if (bodies && (touchesBall(a) || touchesBall(b))) return true;
            if (touchesBall(a) && touchesBall(b)) return true;
        }
    }
    return false;
}

void World::callPushing(const char* call) {
    Vec2 spot;
    if (furthestFreeSpot(spot)) ball.pos = spot;
    ball.vel = {0, 0};
    progress_pos_ = ball.pos;
    progress_timer_ = 0;
    pushing_timer_ = 0;
    pushing_seen_time_ = -1e9;
    pushing_calls++;
    last_call = call;
    last_call_time = time;
    logEvent(std::strcmp(call, "pushing") == 0 ? RefEvent::Pushing : RefEvent::PushingNoGoal);
}

void World::callMultipleDefense(Robot& r) {
    Vec2 spot;
    if (!furthestFreeSpot(spot)) return;  // 空きが無ければ次のコマでもう一度
    r.pos = spot;
    r.vel = {0, 0};
    r.omega = 0;
    multiple_defense_calls++;
    last_call = "multiple defense";
    last_call_time = time;
    logEvent(RefEvent::MultipleDefense, &r);
}

// ペナルティエリアの中の判定（ルール 2.6）。両方が同時に起きたらプッシングを先に取る
void World::insidePenaltyArea(double dt) {
    if (p.pushing_rule && pushingNow()) {
        pushing_timer_ += dt;
        if (pushing_timer_ >= p.pushing_goal_time) pushing_seen_time_ = time;
        if (pushing_timer_ >= p.pushing_call_time) callPushing();
    } else {
        pushing_timer_ = 0;
    }

    // マルチプルディフェンス: 同じチームの 2 台が同じペナルティエリアに一部でも入っていたら、
    // ボールから遠いほうを中立点へ移す
    for (int team = 0; team < 2; team++) {
        for (int side = 0; side < 2; side++) {
            Robot* far = nullptr;
            int count = 0;
            for (Robot& r : robots) {
                if (!r.active() || r.team != team || (r.pos.x > 0) != (side == 1) || !partlyInPenaltyArea(r)) continue;
                count++;
                if (!far || (r.pos - ball.pos).len() > (far->pos - ball.pos).len()) far = &r;
            }
            double& timer = multi_timer_[team][side];
            if (!p.multiple_defense_rule || count < 2) {
                timer = 0;
                continue;
            }
            timer += dt;
            if (timer >= p.multiple_defense_call_time) {
                callMultipleDefense(*far);
                timer = 0;
            }
        }
    }
}

void World::sendOff(Robot& r, const char* reason) {
    if (!r.onField()) return;
    r.out_reason = reason;
    r.penalty_left = p.out_penalty_time;
    r.penalties++;
    r.vel = {0, 0};
    r.omega = 0;
    r.cmd = Command{};
    r.delayed.clear();  // ためていた指令も捨てる（戻ったときに古い指令で動かない）
    r.cam_frames.clear();
    logEvent(RefEvent::OutOfBounds, &r);
}

double Robot::frontFov(const Params& p) const { return front_cam_fov > 0 ? front_cam_fov : p.front_cam_fov_deg; }
double Robot::backFov(const Params& p) const { return back_cam_fov > 0 ? back_cam_fov : p.back_cam_fov_deg; }

void World::setEnabled(Robot& r, bool on, bool atHome) {
    if (on == !r.disabled) return;
    r.vel = {0, 0};
    r.omega = 0;
    r.cmd = Command{};
    r.delayed.clear();
    r.cam_frames.clear();
    r.held = false;
    r.outside_time = 0;
    r.pushed_out = false;
    if (!on) {
        r.disabled = true;
        return;
    }
    r.disabled = false;
    r.penalty_left = 0;
    r.theta = r.theta0;
    Vec2 spot{0, 0};
    if (atHome) r.pos = kickoffSpot((size_t)(&r - robots.data()), -1);  // 中立のキックオフと同じ位置
    else if (furthestFreeSpot(spot)) r.pos = spot;  // 空きが無ければ、もとの場所から
}

void World::returnRobot(Robot& r) {
    Vec2 best{0, 0};
    if (!furthestFreeSpot(best)) {  // 空きが無ければ次のコマでもう一度探す
        r.penalty_left = 1e-6;
        return;
    }
    r.penalty_left = 0;
    r.pos = best;
    r.vel = {0, 0};
    r.omega = 0;
    r.theta = r.theta0 + kPi;
    logEvent(RefEvent::Return, &r);
}

bool World::outsideLines(const Robot& r) const {
    return std::fabs(r.pos.x) > field.line_len / 2 || std::fabs(r.pos.y) > field.line_wid / 2;
}

void World::bringInside(Robot& r) {
    const double mx = field.line_len / 2 - r.shape.radius, my = field.line_wid / 2 - r.shape.radius;
    r.pos = {std::clamp(r.pos.x, -mx, mx), std::clamp(r.pos.y, -my, my)};
    r.vel = {0, 0};
    r.omega = 0;
    r.outside_time = 0;
}

// 場外（ルール 2.8）: 退場中の残り時間を減らし、自動審判が入っていれば場外を取る
void World::outOfBounds(double dt) {
    for (Robot& r : robots) {
        if (r.disabled) continue;  // 無効の機体は戻らない
        if (!r.onField()) {
            r.penalty_left -= dt;
            if (r.penalty_left <= 0) returnRobot(r);
            continue;
        }
        // 練習用: 白線の外にしばらくいたら、内側の一番近い所へ戻す
        if (p.auto_return_time > 0 && !r.held && outsideLines(r)) {
            r.outside_time += dt;
            if (r.outside_time >= p.auto_return_time) bringInside(r);
        } else {
            r.outside_time = 0;
        }
        if (!p.out_of_bounds_rule || r.held) {
            r.pushed_out = false;
            continue;
        }
        if (!touchingWall(r) && !fullyInPenaltyArea(r)) {
            r.pushed_out = false;  // 自分でフィールドへ戻った
            continue;
        }
        // 相手ロボットに押されている最中なら「pushed out」として退場にしない（ルール 2.8）。
        // 直接触れている場合と、間にボールをはさんで押されている場合の両方
        bool pushed = false;
        bool touchingBall = (ball.pos - r.pos).len() < r.shape.radius + p.ball_radius + p.pushed_out_gap;
        for (const Robot& o : robots) {
            if (!o.active() || o.team == r.team) continue;
            if ((o.pos - r.pos).len() < o.shape.radius + r.shape.radius + p.pushed_out_gap) pushed = true;
            bool oppTouchingBall = (ball.pos - o.pos).len() < o.shape.radius + p.ball_radius + p.pushed_out_gap;
            if (touchingBall && oppTouchingBall) pushed = true;
        }
        if (pushed) {
            if (!r.pushed_out) {  // 押し出された瞬間に一度だけ判定を出す
                r.pushed_out = true;
                last_call = "pushed out";
                last_call_time = time;
                logEvent(RefEvent::PushedOut, &r);
            }
        } else if (r.pushed_out) {
            // 押していた相手が離れた。退場にはせず、審判がフィールドへ少し戻す
            pushBack(r);
            r.pushed_out = false;
        } else {
            sendOff(r, touchingWall(r) ? "wall" : "penalty area");
        }
    }
}

// pushed out のロボットを、場外にならない位置まで少しだけ動かす（向きは変えない）
void World::pushBack(Robot& r) {
    const double margin = 0.02;  // 「少し」の量（仮）
    double mx = field.total_len / 2 - r.shape.radius - margin, my = field.total_wid / 2 - r.shape.radius - margin;
    r.pos.x = std::clamp(r.pos.x, -mx, mx);
    r.pos.y = std::clamp(r.pos.y, -my, my);
    // ペナルティエリアに丸ごと入っていたら、エリアのふちから外へ向かって押し出す
    const double target = margin - r.shape.radius;  // エリアのふちまでの距離がこれ以上なら「一部だけ入っている」
    for (int i = 0; i < 200 && penaltyAreaDist(r.pos) < target; i++) {
        const double e = 1e-4;
        Vec2 g{penaltyAreaDist(r.pos + Vec2{e, 0}) - penaltyAreaDist(r.pos - Vec2{e, 0}),
               penaltyAreaDist(r.pos + Vec2{0, e}) - penaltyAreaDist(r.pos - Vec2{0, e})};
        if (g.len() < 1e-12) break;
        r.pos += g * (0.005 / g.len());
    }
    r.vel = {0, 0};
    r.omega = 0;
}

bool World::onLine(Vec2 point) const {
    for (const Segment& s : lines) {
        if ((point - closestOnSegment(point, s)).len() <= field.line_thick / 2) return true;
    }
    return false;
}

Vec2 World::lineSensorPos(const Robot& r, int i) const {
    double a = deg2rad(360.0 * i / std::max(1, r.shape.line_count));
    return r.pos + (front(r.theta) * std::cos(a) + right(r.theta) * std::sin(a)) * r.shape.line_ring_radius;
}

bool World::isCaught(const Robot& r) const {
    Vec2 d = ball.pos - r.pos;
    double ang = wrap180(rad2deg(r.theta - std::atan2(d.y, d.x)));
    return std::fabs(ang) < p.catch_angle_deg &&
           d.len() < r.shape.ballSeat(p.ball_radius) + p.catch_gap;
}

SensorData World::sense(const Robot& r) {
    SensorData s;
    s.time_ms = time * 1000.0;
    std::normal_distribution<double> gauss(0.0, 1.0);

    // ロボットから見た方向（正面 0 度・時計回り）
    auto roboAngle = [&](Vec2 target) {
        Vec2 d = target - r.pos;
        return wrap360(rad2deg(r.theta - std::atan2(d.y, d.x)));
    };

    s.front_cam_fov_deg = r.frontFov(p);
    s.back_cam_fov_deg = r.backFov(p);
    s.omni_dist200_m = p.omni_dist200_m;

    // ボール: ほかのロボットの陰に入ると見えない
    Vec2 toBall = ball.pos - r.pos;
    bool hidden = false;
    for (const Robot& o : robots) {
        if (&o == &r || !o.active()) continue;
        Vec2 c = closestOnSegment(o.pos, {r.pos, ball.pos});
        if ((o.pos - c).len() < o.shape.radius * 0.8) hidden = true;
    }
    double strength = p.ir_k / std::max(toBall.len(), 0.01) + gauss(rng_) * p.ir_strength_sigma;
    if (!hidden && strength >= 1.0) {
        s.ball_found = true;
        s.ball_angle = (int)std::lround(wrap360(roboAngle(ball.pos) + gauss(rng_) * p.ir_angle_sigma_deg)) % 360;
        s.ball_strength = (int)std::clamp(std::lround(strength), 1L, 255L);
    }
    if (!hidden) {
        double a = wrap180(roboAngle(ball.pos));
        if (std::fabs(a) < r.frontFov(p) / 2 && toBall.len() < p.cam_ball_range) {
            s.cam_ball_seen = true;
            s.cam_ball_angle = a;
            s.cam_ball_dist = toBall.len();
        }
    }

    s.heading_deg = wrap180(rad2deg(r.theta0 - r.theta) + gauss(rng_) * p.compass_sigma_deg);

    s.line_count = std::min(r.shape.line_count, (int)s.line.size());
    for (int i = 0; i < s.line_count; i++) s.line[i] = onLine(lineSensorPos(r, i));
    s.wheel_count = std::min((int)r.shape.wheel_angle_deg.size(), (int)s.wheel_angle_deg.size());
    for (int i = 0; i < s.wheel_count; i++) s.wheel_angle_deg[i] = r.shape.wheel_angle_deg[i];

    double lx = field.line_len / 2;
    Vec2 oppGoal = {r.team == 0 ? lx : -lx, 0};
    Vec2 ownGoal = {r.team == 0 ? -lx : lx, 0};
    s.opp_goal_angle = roboAngle(oppGoal);
    s.opp_goal_dist = (oppGoal - r.pos).len();
    s.own_goal_angle = roboAngle(ownGoal);
    s.own_goal_dist = (ownGoal - r.pos).len();

    // カメラに映るゴール。区間が分かれたら一番広いものを使う
    auto widest = [](const std::vector<GoalSpan>& spans) {
        GoalSpan best{0, 0};
        for (const GoalSpan& g : spans) if (g.hi - g.lo > best.hi - best.lo) best = g;
        return best;
    };
    auto front = goalView(r, false, 0.0, r.frontFov(p));
    if (!front.empty()) {
        GoalSpan g = widest(front);
        s.front_goal_seen = true;
        s.front_goal_angle = (g.lo + g.hi) / 2;
        s.front_goal_width_deg = g.hi - g.lo;
    }
    auto back = goalView(r, true, p.back_cam_center_deg, r.backFov(p));
    if (!back.empty()) {
        GoalSpan g = widest(back);
        s.back_goal_seen = true;
        s.back_goal_angle = wrap360(p.back_cam_center_deg + (g.lo + g.hi) / 2);
    }

    s.ball_caught = isCaught(r);
    s.kick_ready = r.kick_timer <= 0;
    return s;
}

void World::delayCamera(Robot& r) const {
    if (r.cam_delay <= 0) {
        r.cam_frames.clear();
        return;
    }
    SensorData& s = r.last_sensor;
    r.cam_frames.push_back(s);
    // 遅れの時間がたったもののうち、いちばん新しいものを使う（まだ無ければ、最初に撮ったもの）
    while (r.cam_frames.size() > 1 && r.cam_frames[1].time_ms <= s.time_ms - r.cam_delay * 1000 + 1e-6) r.cam_frames.pop_front();
    const SensorData& f = r.cam_frames.front();
    s.own_goal_angle = f.own_goal_angle;
    s.own_goal_dist = f.own_goal_dist;
    s.opp_goal_angle = f.opp_goal_angle;
    s.opp_goal_dist = f.opp_goal_dist;
    s.cam_ball_seen = f.cam_ball_seen;
    s.cam_ball_angle = f.cam_ball_angle;
    s.cam_ball_dist = f.cam_ball_dist;
    s.front_goal_seen = f.front_goal_seen;
    s.front_goal_angle = f.front_goal_angle;
    s.front_goal_width_deg = f.front_goal_width_deg;
    s.back_goal_seen = f.back_goal_seen;
    s.back_goal_angle = f.back_goal_angle;
}

std::vector<GoalSpan> World::goalView(const Robot& r, bool ownGoal, double center, double fov) const {
    std::vector<GoalSpan> spans;
    // 自ゴールの向き: チーム 0 は -x 側
    double gx = field.line_len / 2 * ((r.team == 0) == ownGoal ? -1 : 1);
    if ((gx - r.pos.x) * gx <= 0) return spans;  // ゴールの線より奥（ゴールの中や裏）にいると見えない
    // カメラの向きを 0 とした角度（時計回りがプラス）
    auto camAngle = [&](Vec2 target) {
        Vec2 d = target - r.pos;
        return wrap180(rad2deg(r.theta - std::atan2(d.y, d.x)) - center);
    };
    double a = camAngle({gx, field.goal_w / 2}), b = camAngle({gx, -field.goal_w / 2});
    double lo = std::max(std::min(a, b), -fov / 2), hi = std::min(std::max(a, b), fov / 2);
    if (std::fabs(a - b) > 180 || lo >= hi) return spans;  // 視野の外
    spans.push_back({lo, hi});

    // ほかのロボットの陰になった角度を取り除く（敵も味方も、ゴールより手前にいれば隠す）
    double goalDist = std::fabs(gx - r.pos.x);
    for (const Robot& o : robots) {
        if (&o == &r || !o.active()) continue;
        Vec2 d = o.pos - r.pos;
        double dist = d.len();
        if (dist <= o.shape.radius || std::fabs(d.x) > goalDist) continue;
        double c = camAngle(o.pos), half = rad2deg(std::asin(std::min(1.0, o.shape.radius / dist)));
        std::vector<GoalSpan> rest;
        for (const GoalSpan& g : spans) {
            if (c - half > g.lo) rest.push_back({g.lo, std::min(g.hi, c - half)});
            if (c + half < g.hi) rest.push_back({std::max(g.lo, c + half), g.hi});
        }
        spans.clear();
        for (const GoalSpan& g : rest) if (g.hi - g.lo > 0.5) spans.push_back(g);  // 0.5 度未満のすき間は映らない
    }
    return spans;
}

// モーター値からロボットの動きを決める（オムニホイール。車輪の数と位置は Robot::shape）。
// 車輪 i の速さ s_i = (車輪の向き t_i)・(ロボットの速度 v) + 車輪までの距離 d × 回転の速さ w になるような
// v と w を、最小二乗（車輪どうしが食い違うときは、いちばん近くなる動き）で求める。
// 4 輪が 90 度おきなら v = Σ t_i s_i / 2、w = Σ s_i / (4d) と同じになる
void World::driveRobot(Robot& r, double dt) {
    Vec2 f = front(r.theta), rt = right(r.theta);
    const double topSpeed = r.max_wheel_speed > 0 ? r.max_wheel_speed : p.max_wheel_speed;
    const double d = r.shape.wheel_dist;
    double m[3][3] = {}, rhs[3] = {};  // 正規方程式（未知数は 速度 x, 速度 y, 時計回りの回転の速さ）
    const int n = std::min((int)r.shape.wheel_angle_deg.size(), (int)r.cmd.motor.size());
    for (int i = 0; i < n; i++) {
        double a = deg2rad(r.shape.wheel_angle_deg[i]);
        // 頭脳が 0 で割るなどして数にならない値（NaN・無限大）を返したら、その車輪は止める（位置まで壊れるのを防ぐ）
        const double motor = std::isfinite(r.cmd.motor[i]) ? r.cmd.motor[i] : 0.0;
        double s = std::clamp(motor, -255.0, 255.0) / 255.0 * topSpeed;
        Vec2 t = f * (-std::sin(a)) + rt * std::cos(a);  // 車輪が地面を蹴って進む向き
        double row[3] = {t.x, t.y, d};
        for (int j = 0; j < 3; j++) {
            for (int k = 0; k < 3; k++) m[j][k] += row[j] * row[k];
            rhs[j] += row[j] * s;
        }
    }
    double sol[3] = {0, 0, 0};
    solve3(m, rhs, sol);
    Vec2 targetVel{sol[0], sol[1]};
    double targetCw = sol[2];  // 時計回りの回転速度

    // 指令にすぐには追いつかない（遅れ）＋ 加速度の上限
    Vec2 dv = (targetVel - r.vel) * std::min(1.0, dt / p.motor_tau);
    // いまの動きに逆らう向き（止まる・逆へ切り返す）なら、ブレーキの上限を使う（書いていなければ加速と同じ）
    const bool braking = r.max_brake > 0 && dv.dot(r.vel) < 0;
    double maxDv = (braking ? r.max_brake : r.max_accel > 0 ? r.max_accel : p.max_accel) * dt;
    if (dv.len() > maxDv) dv = dv.normalized() * maxDv;
    double dw = (-targetCw - r.omega) * std::min(1.0, dt / p.motor_tau);
    // 床のグリップ: 車輪のところで要る速さの変化（進む分と回る分）が、床が押し返せる上限を超えたら滑る。
    // 滑っている間は上限が slip_ratio 倍に下がるので、いったん滑ると思った向きからふくらむ・止まるまで流れる
    r.slipping = r.slipping && r.shape.grip > 0;
    if (r.shape.grip > 0) {
        double limit = r.shape.grip * 9.81 * dt * (r.slipping ? p.slip_ratio : 1.0);
        double need = std::hypot(dv.len(), dw * d);
        r.slipping = need > limit;
        if (r.slipping) {
            dv = dv * (limit / need);
            dw *= limit / need;
        }
    }
    r.vel += dv;
    r.omega += dw;

    r.pos += r.vel * dt;
    r.theta += r.omega * dt;
}

// ぶつかったときに使う重さ。基準の重さ（Params::robot_mass）からの差を、mass_effect の割合だけ効かせる
double World::collisionMass(const RobotShape& sh) const {
    return std::max(0.05, p.robot_mass + p.mass_effect * (sh.mass - p.robot_mass));
}

void World::collide() {
    for (Robot& r : robots) {
        if (!r.active()) continue;
        for (const Segment& w : walls) circleVsSegment(r.pos, r.vel, r.shape.radius, w, 0.0);
    }
    for (size_t i = 0; i < robots.size(); i++) {
        for (size_t j = i + 1; j < robots.size(); j++) {
            if (!robots[i].active() || !robots[j].active()) continue;
            circleVsCircle(robots[i].pos, robots[i].vel, robots[i].shape.radius, collisionMass(robots[i].shape),
                           robots[j].pos, robots[j].vel, robots[j].shape.radius, collisionMass(robots[j].shape), 0.2,
                           p.robot_contact_friction);
        }
    }
    for (size_t i = 0; i < robots.size(); i++) {
        Robot& r = inTurn(i);
        if (!r.active()) continue;
        ballVsRobot(r);
    }
    if (ball_fixed) return;
    for (const Segment& w : walls) circleVsSegment(ball.pos, ball.vel, p.ball_radius, w, p.ball_wall_restitution);
    // 強く押されて 1 コマで壁を越えると、壁は外側へ押し出してしまう。外周の内側に必ず収める
    const double ix = field.total_len / 2 - p.ball_radius, iy = field.total_wid / 2 - p.ball_radius;
    if (std::fabs(ball.pos.x) > ix) {
        ball.pos.x = std::copysign(ix, ball.pos.x);
        if (ball.vel.x * ball.pos.x > 0) ball.vel.x = 0;
    }
    if (std::fabs(ball.pos.y) > iy) {
        ball.pos.y = std::copysign(iy, ball.pos.y);
        if (ball.vel.y * ball.pos.y > 0) ball.vel.y = 0;
    }
}

// ボールとロボット 1 台。ロボットの形（かき込み口のくぼみも含む）に重ならない位置へ離し、ぶつかる向きの速度をやり取りする。
// 口の壁はロボットと一緒に回るので、回っている速さも入れる（回るとボールは口の外へ押し出されていく）
void World::ballVsRobot(Robot& r) {
    const RobotShape& sh = r.shape;
    Vec2 f = front(r.theta), rt = right(r.theta), d = ball.pos - r.pos;
    double fx = d.dot(f), ry = d.dot(rt);
    double dist = sh.distance(fx, ry);
    if (dist <= p.ball_radius + 0.001) ball_free = false;  // ロボットに触れた
    double overlap = p.ball_radius - dist;
    if (overlap <= 0) return;
    // 押し出す向き = 形の外側への向き（距離の変わり方から求める）
    const double e = 1e-5;
    Vec2 n = f * (sh.distance(fx + e, ry) - sh.distance(fx - e, ry)) + rt * (sh.distance(fx, ry + e) - sh.distance(fx, ry - e));
    n = n.len() > 1e-12 ? n.normalized() : (d.len() > 1e-9 ? d.normalized() : f);
    // 固定中のボールは「とても重い球」として扱い、ロボットだけが押し返される
    double mr = collisionMass(sh);
    double mb = ball_fixed ? 1e9 : p.ball_mass, wa = mb / (mr + mb), wb = mr / (mr + mb);
    r.pos -= n * (overlap * wa);
    ball.pos += n * (overlap * wb);
    Vec2 arm = ball.pos - n * p.ball_radius - r.pos;  // 中心から、触れている点まで
    Vec2 pointVel = r.vel + Vec2{-arm.y, arm.x} * r.omega;
    double vn = (ball.vel - pointVel).dot(n);
    if (vn < 0) {
        double j = -(1 + p.ball_robot_restitution) * vn;
        r.vel -= n * (j * wa);
        ball.vel += n * (j * wb);
    }
}

void World::logRobot(const Robot& r, RobotEvent::Kind kind, int from, int to) {
    RobotEvent e;
    e.time = time;
    e.kind = kind;
    e.team = r.team;
    e.label = r.label;
    e.from = from;
    e.to = to;
    if (r.ctrl) e.brain = r.ctrl->name();
    robot_log.push_back(e);
    if (robot_log.size() > 20000) robot_log.erase(robot_log.begin(), robot_log.begin() + 5000);
}

// 行動ログ: センサーと指令の変わり目を記録する。log_settle_time 続いた変化だけを拾う
void World::trackRobot(Robot& r, double dt) {
    const SensorData& s = r.last_sensor;
    bool line = false;
    for (bool b : s.line) line = line || b;
    const bool now[4] = {s.ball_caught, s.ball_found, line, r.cmd.dribble};
    const int state = r.ctrl ? r.ctrl->debugState() : -1;
    Robot::Track& t = r.track;
    if (!t.started) {  // 最初のコマは今の様子を覚えるだけ
        t.started = true;
        for (int i = 0; i < 4; i++) t.stable[i] = now[i];
        t.state = t.state_cand = state;
        return;
    }
    static const RobotEvent::Kind kOn[4] = {RobotEvent::Catch, RobotEvent::BallFound, RobotEvent::LineOn, RobotEvent::DribbleOn};
    static const RobotEvent::Kind kOff[4] = {RobotEvent::Release, RobotEvent::BallLost, RobotEvent::LineOff, RobotEvent::DribbleOff};
    for (int i = 0; i < 4; i++) {
        if (now[i] == t.stable[i]) {
            t.since[i] = 0;
            continue;
        }
        t.since[i] += dt;
        if (t.since[i] < p.log_settle_time) continue;
        t.stable[i] = now[i];
        t.since[i] = 0;
        logRobot(r, now[i] ? kOn[i] : kOff[i]);
    }
    if (state != t.state_cand) {
        t.state_cand = state;
        t.state_since = 0;
    }
    t.state_since += dt;
    if (t.state_cand != t.state && t.state_since >= p.log_settle_time) {
        if (t.state >= 0 && t.state_cand >= 0) logRobot(r, RobotEvent::State, t.state, t.state_cand);
        t.state = t.state_cand;
    }
}

void World::step(double dt) {
    // 得点のあとの待ち時間: 機体もボールもキックオフの位置で止めておく（頭脳も止める。時計は進む）
    if (restart_left_ > 0) {
        restart_left_ = std::max(0.0, restart_left_ - dt);
        for (Robot& r : robots) {
            r.vel = {0, 0};
            r.omega = 0;
            r.cmd = Command{};
            r.delayed.clear();
            r.cam_frames.clear();
        }
        ball.vel = {0, 0};
        time += dt;
        refreshSensors();
        return;
    }
    for (Robot& r : robots) {
        if (!r.onField()) continue;  // 退場中は頭脳も止める
        r.last_sensor = sense(r);
        delayCamera(r);
        if (r.ctrl) {
            Command c = r.ctrl->update(r.last_sensor);
            // 処理の遅れ: 指令をためておき、決めた時間がたったものから届ける（それまでは前の指令のまま。最初は止まっている）
            const double delay = r.delay >= 0 ? r.delay : p.brain_delay;
            if (delay > 0) {
                r.delayed.push_back({time + delay, c});
                while (!r.delayed.empty() && r.delayed.front().first <= time + 1e-9) {
                    r.cmd = r.delayed.front().second;
                    r.delayed.pop_front();
                }
            } else {
                r.delayed.clear();
                r.cmd = c;
            }
        }
        if (!r.held) trackRobot(r, dt);
    }

    reverse_order_ = !reverse_order_;
    for (size_t i = 0; i < robots.size(); i++) {
        Robot& r = inTurn(i);
        if (!r.active()) {  // 退場中・持ち上げ中は動かない
            r.vel = {0, 0};
            r.omega = 0;
            continue;
        }
        driveRobot(r, dt);
        r.kick_timer -= dt;
        r.dribble_lock -= dt;
        if (r.cmd.kick && r.kick_timer <= 0) {
            r.kick_timer = p.kick_cooldown;
            r.dribble_lock = p.dribble_kick_lock;
            logRobot(r, isCaught(r) ? RobotEvent::Kick : RobotEvent::KickMiss);
            if (isCaught(r) && !ball_fixed) ball.vel = r.vel + front(r.theta) * (r.kick_speed > 0 ? r.kick_speed : p.kick_speed);
        } else if (r.cmd.dribble && !ball_fixed && r.dribble_lock <= 0) {
            // ドリブラー: 捕球部のボールを、正面の定位置（ロボットと一緒に動く点）へ引き寄せる
            Vec2 d = ball.pos - r.pos;
            double ang = wrap180(rad2deg(r.theta - std::atan2(d.y, d.x)));
            double hold = r.shape.ballSeat(p.ball_radius);  // かき込み口があれば口の奥
            if (std::fabs(ang) < p.catch_angle_deg && d.len() < hold + p.dribble_reach) {
                Vec2 arm = front(r.theta) * hold;
                Vec2 spotVel = r.vel + Vec2{-arm.y, arm.x} * r.omega;  // 回転も含めた定位置の速度
                Vec2 want = spotVel + (r.pos + arm - ball.pos) * p.dribble_pull;
                if (r.dribble_accel > 0) {  // 引き留める力に上限があれば、急な動きについていけずに外れる
                    const Vec2 pull = want - ball.vel;
                    const double most = r.dribble_accel * dt;
                    if (pull.len() > most) want = ball.vel + pull * (most / pull.len());
                }
                ball.vel = want;
            }
        }
    }

    // ボール: 転がり摩擦で少しずつ止まる
    if (ball_fixed) ball.vel = {0, 0};
    double speed = ball.vel.len();
    bool noFriction = ball_frictionless && ball_free;  // 摩擦なしモードで、まだロボットに触れていない
    if (speed > 0 && !noFriction) ball.vel = ball.vel * (std::max(0.0, speed - p.ball_friction * dt) / speed);
    // 壁際の傾斜: 外周の壁に近いと内側へ転がり戻る（ゴールの前後には傾斜が無い）
    {
        const double accel = 9.8 * (5.0 / 7.0) * field.wedge_rise / field.wedge_base;  // 転がる球が斜面で受ける加速度
        double wx = field.total_len / 2, wy = field.total_wid / 2;
        if (wy - std::fabs(ball.pos.y) < field.wedge_base) ball.vel.y -= (ball.pos.y > 0 ? accel : -accel) * dt;
        if (wx - std::fabs(ball.pos.x) < field.wedge_base && std::fabs(ball.pos.y) > field.goal_w / 2)
            ball.vel.x -= (ball.pos.x > 0 ? accel : -accel) * dt;
    }
    ball.pos += ball.vel * dt;

    // ロボットと壁に挟まれたときのために 2 回解く
    collide();
    collide();
    outOfBounds(dt);
    insidePenaltyArea(dt);

    time += dt;

    // 得点: ボールの中心がゴールの中へ入ったら（奥の板より後ろは、ゴールの裏なので数えない）
    double lx = field.line_len / 2;
    if (std::fabs(ball.pos.x) > lx + 0.01 && std::fabs(ball.pos.x) < lx + field.goal_d && std::fabs(ball.pos.y) < field.goal_w / 2) {
        if (p.goal_kickoff && p.pushing_rule && time - pushing_seen_time_ < p.pushing_goal_window) {
            callPushing("pushing (no goal)");  // プッシングの結果のゴールは認めない
        } else if (p.goal_kickoff) {
            awardGoal(ball.pos.x > 0 ? 0 : 1);
        } else if (p.goal_recenter && !ball_fixed) {
            ball.pos = {0, 0};
            ball.vel = {0, 0};
        }
    }
    referee(dt);

    // 画面に描くのは動かしたあとの位置なので、白線の反応も今の位置で測り直しておく
    // （頭脳には次のコマの最初に測り直したものを渡すので、頭脳の動きは変わらない）
    refreshSensors();
}

}  // namespace rcj
