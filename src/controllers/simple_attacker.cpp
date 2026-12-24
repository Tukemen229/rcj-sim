// かんたんなアタッカー: ボールの後ろへ回り込み、正面に捉えたら相手ゴールへ押して蹴る。
#include "drive.h"
#include "samples.h"

namespace rcj {
namespace {

class SimpleAttacker : public Controller {
public:
    const char* name() const override { return "SimpleAttacker"; }

    Command update(const SensorData& s) override {
        // 復帰直後など向きが大きくずれているときは、まずその場で向きを直す
        double turn = headingHold(s);
        if (std::fabs(s.heading_deg) > 45) return omniDrive(s, 0, 0, turn);

        // ゴールの見え方から、自分の位置を求める（向きはほぼ 0 度に保っている前提）
        //   前 = 相手ゴール方向の距離、右 = 横方向の距離
        Vec2 own = polar(s.own_goal_angle, s.own_goal_dist);
        Vec2 opp = polar(s.opp_goal_angle, s.opp_goal_dist);
        Vec2 center = (own + opp) * 0.5;  // フィールド中央は両ゴールの中間
        double centerAngle = rad2deg(std::atan2(center.y, center.x));

        // ペナルティエリアの前では、完全に入って退場にならないよう中央へ引き返す。
        // 自ゴール前はもっと手前で引き返す（味方ディフェンスをエリアへ押し込まないため）
        bool atOppArea = opp.x < kAreaDepth && std::fabs(opp.y) < kAreaHalfWidth;
        bool atOwnArea = -own.x < kOwnZoneDepth && std::fabs(own.y) < kAreaHalfWidth;
        if (atOppArea || atOwnArea) {
            Command c = omniDrive(s, centerAngle, 170, turn);
            c.kick = atOppArea && s.ball_caught && s.kick_ready;
            return c;
        }

        // 白線の手前 kFence より外へは出ない。白線と壁の間は 12cm しかなく、線を踏んでから
        // 止まろうとしても間に合わないので、ゴールの見え方から求めた位置で早めに引き返す。
        // （外へ出たボールは追わない。壁際の傾斜か審判が戻してくれる）
        double halfLen = (opp.x - own.x) / 2;
        double margin = std::min(halfLen - std::fabs(center.x), kHalfWidth - std::fabs(center.y)) - kFence;
        bool lineSeen = false;
        for (bool on : s.line) lineSeen = lineSeen || on;
        if (margin < 0 || lineSeen) return omniDrive(s, centerAngle, 170, turn);

        // 外周に近いほど速さを抑える（止まれる速さまで）
        double speedLimit = 40 + 288 * std::sqrt(margin);
        auto drive = [&](double angle, double speed) { return omniDrive(s, angle, std::min(speed, speedLimit), turn); };

        if (!s.ball_found) {
            // 見失ったら中央へ戻る（ほかのロボットの陰から出るためにも動く）
            return drive(centerAngle, center.len() > 0.15 ? 120 : 0);
        }

        double ball = wrap180(s.ball_angle);

        if (s.ball_caught) {
            double goal = wrap180(s.opp_goal_angle);
            Command c = drive(goal, 200);
            c.kick = s.kick_ready && std::fabs(goal) < 12;
            return c;
        }

        if (std::fabs(ball) < 15) return drive(ball, 200);

        // 回り込み: 近いほどボールの方向より大きく外へふくらむ
        double closeness = std::clamp((s.ball_strength - 25) / 45.0, 0.0, 1.0);
        double offset = 75 * closeness;
        return drive(ball + (ball > 0 ? offset : -offset), 170);
    }

private:
    // ロボットから見た (前, 右) の位置に直す
    static Vec2 polar(double angle_deg, double dist) {
        return {std::cos(deg2rad(angle_deg)) * dist, std::sin(deg2rad(angle_deg)) * dist};
    }

    static constexpr double kAreaDepth = 0.30;      // ゴールラインからこの距離より近づかない
    static constexpr double kOwnZoneDepth = 0.62;   // 自ゴール前はここまで（ディフェンスの持ち場）
    static constexpr double kAreaHalfWidth = 0.50;  // ペナルティエリアの幅の半分 + 余裕
    static constexpr double kHalfWidth = 0.79;      // 白線の長方形の短辺の半分
    static constexpr double kFence = 0.11;          // 中心が白線へこれより近づいたら引き返す
};

}  // namespace

std::unique_ptr<Controller> makeSimpleAttacker() { return std::make_unique<SimpleAttacker>(); }

}  // namespace rcj
