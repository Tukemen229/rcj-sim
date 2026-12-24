// かんたんなディフェンス: 自ゴールの前に立ち、ボールのある側へ横に動く。
#include "drive.h"
#include "samples.h"

namespace rcj {
namespace {

class SimpleDefender : public Controller {
public:
    const char* name() const override { return "SimpleDefender"; }

    Command update(const SensorData& s) override {
        const double kStandDist = 0.36;  // ゴールからこれだけ前に立つ
        const double kSideLimit = 0.22;  // 左右に動いてよい幅

        double turn = headingHold(s);
        if (std::fabs(s.heading_deg) > 45) return omniDrive(s, 0, 0, turn);  // 復帰直後など

        // ゴールから見た自分の位置（前 / 右）
        double g = deg2rad(s.own_goal_angle);
        double posFront = -std::cos(g) * s.own_goal_dist;
        double posRight = -std::sin(g) * s.own_goal_dist;

        double targetRight = 0;
        if (s.ball_found) {
            targetRight = std::clamp(posRight + 0.5 * std::sin(deg2rad(s.ball_angle)), -kSideLimit, kSideLimit);
        }

        double errFront = kStandDist - posFront;
        double errRight = targetRight - posRight;
        double err = std::sqrt(errFront * errFront + errRight * errRight);
        double speed = err < 0.01 ? 0 : std::min(220.0, err * 900);

        Command c = omniDrive(s, rad2deg(std::atan2(errRight, errFront)), speed, turn);
        c.kick = s.ball_caught && s.kick_ready;
        return c;
    }
};

}  // namespace

std::unique_ptr<Controller> makeSimpleDefender() { return std::make_unique<SimpleDefender>(); }

}  // namespace rcj
