#include "air_loader.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <filesystem>

#include "firmware/fw_api.h"
#include "process.h"
#include "sim/vec2.h"

#ifndef RCJ_SOURCE_DIR
#define RCJ_SOURCE_DIR ""
#define RCJ_BUILD_DIR ""
#endif

namespace rcj {
namespace {

namespace fs = std::filesystem;

class AirFirmware : public Controller {
public:
    // lib を 1 台ぶんだけ読み込む
    bool open(const std::string& lib, const std::string& copyDir) {
        std::string err;
        if (!lib_.open(lib, copyDir, err)) {
            std::fprintf(stderr, "AIR firmware: %s\n", err.c_str());
            return false;
        }
        setup_ = (void (*)(int, int))lib_.symbol("fw_setup");
        loop_ = (void (*)(const FwInput*, FwOutput*))lib_.symbol("fw_loop");
        name_fn_ = (const char* (*)())lib_.symbol("fw_name");
        return setup_ && loop_;
    }
    void setup(AirRole role, int team) {
        setup_(team == 0 ? 1 : 0, role == AirRole::Attack ? FW_ROLE_ATTACK : FW_ROLE_DEFENCE);
        name_ = name_fn_ ? name_fn_() : "AIR firmware";  // 名前は役割で変わるので、役割を決めてから読む
    }

    const char* name() const override { return name_.c_str(); }
    int debugState() const override { return state_; }

    Command update(const SensorData& s) override {
        FwInput in{};
        in.time_ms = s.time_ms;
        in.ball_found = s.ball_found;
        in.ball_angle = s.ball_angle;
        in.ball_strength = s.ball_strength;
        in.heading_deg = s.heading_deg;
        for (int i = 0; i < 32; i++) {
            if (s.line[i]) in.line_bits |= (1u << i);
        }
        in.caught = s.ball_caught;
        in.own_goal_angle = s.own_goal_angle;
        in.own_goal_dist = s.own_goal_dist;
        in.opp_goal_angle = s.opp_goal_angle;
        in.opp_goal_dist = s.opp_goal_dist;
        // コート中央は 2 つのゴールの中間
        double og = deg2rad(s.own_goal_angle), pg = deg2rad(s.opp_goal_angle);
        double cf = std::cos(og) * s.own_goal_dist + std::cos(pg) * s.opp_goal_dist;
        double cr = std::sin(og) * s.own_goal_dist + std::sin(pg) * s.opp_goal_dist;
        in.center_angle = wrap360(rad2deg(std::atan2(cr, cf)));
        in.cam_ball_seen = s.cam_ball_seen;
        in.cam_ball_angle = s.cam_ball_angle;
        in.cam_ball_dist = s.cam_ball_dist;
        in.front_goal_seen = s.front_goal_seen;
        in.front_goal_angle = s.front_goal_angle;
        in.front_goal_width_deg = s.front_goal_width_deg;
        in.back_goal_seen = s.back_goal_seen;
        in.back_goal_angle = s.back_goal_angle;
        in.front_cam_fov_deg = s.front_cam_fov_deg;
        in.back_cam_fov_deg = s.back_cam_fov_deg;
        in.omni_dist200_m = s.omni_dist200_m;

        FwOutput out{};
        loop_(&in, &out);

        Command c;
        for (int i = 0; i < 4; i++) c.motor[i] = out.motor[i];
        c.kick = out.kick != 0;
        c.dribble = out.dribble != 0;
        state_ = out.state;
        return c;
    }

private:
    PrivateLib lib_;
    void (*setup_)(int, int) = nullptr;
    void (*loop_)(const FwInput*, FwOutput*) = nullptr;
    const char* (*name_fn_)() = nullptr;
    std::string name_;
    int state_ = -1;
};

// 対戦用を入れておく場所の、この OS の名前
const char* platformName() {
#if defined(_WIN32)
    return "windows-x64";
#elif defined(__APPLE__)
    return "macos";
#else
    return "linux-x64";
#endif
}

}  // namespace

std::unique_ptr<Controller> loadAirLibrary(const std::string& lib, AirRole role, int team, const std::string& copyDir) {
    auto fw = std::make_unique<AirFirmware>();
    if (!fw->open(lib, copyDir)) return nullptr;
    fw->setup(role, team);
    return fw;
}

std::string airOpponentDir() { return (fs::path(RCJ_SOURCE_DIR) / "opponents" / "air").string(); }

bool isAirOpponentVersion(const std::string& s) {
    if (s.size() != 7 || s[4] != '-') return false;
    for (size_t i = 0; i < s.size(); i++)
        if (i != 4 && (s[i] < '0' || s[i] > '9')) return false;
    return true;
}

std::string airOpponentLabel(const std::string& version) {
    if (version == "2026-07") return "7月(世界大会)";
    if (version == "2026-12") return "12月(引退後)";
    if (!isAirOpponentVersion(version)) return version;
    return version.substr(0, 4) + " 年 " + std::to_string(std::atoi(version.c_str() + 5)) + " 月の版";
}

// 版 version の、この OS 用のファイル（あるかどうかは見ない）
static fs::path opponentFile(AirRole role, const std::string& version, const std::string& dir) {
    const std::string name = std::string(role == AirRole::Attack ? "air_attack" : "air_defence") + sharedLibSuffix();
    return fs::path(dir) / version / platformName() / name;
}

std::vector<AirVersion> listAirOpponents(AirRole role, const std::string& dir) {
    std::vector<AirVersion> out;
    std::error_code ec;
    for (const auto& e : fs::directory_iterator(dir, ec)) {
        const std::string v = e.path().filename().string();
        std::error_code missing;
        if (isAirOpponentVersion(v) && fs::exists(opponentFile(role, v, dir), missing)) out.push_back({v, airOpponentLabel(v), false});
    }
    std::sort(out.begin(), out.end(), [](const AirVersion& a, const AirVersion& b) { return a.ref > b.ref; });
    return out;
}

std::string airOpponentPath(AirRole role, const std::string& version, const std::string& dir) {
    const std::vector<AirVersion> all = listAirOpponents(role, dir);
    if (all.empty()) return "";
    for (const AirVersion& v : all)
        if (v.ref == version) return opponentFile(role, version, dir).string();
    return opponentFile(role, all.front().ref, dir).string();
}

bool airOpponentAvailable(AirRole role) { return !airOpponentPath(role).empty(); }

std::unique_ptr<Controller> makeAirOpponent(AirRole role, int team, const std::string& version) {
    if (!airOpponentAvailable(role)) return nullptr;
    return loadAirLibrary(airOpponentPath(role, version), role, team, (fs::path(RCJ_BUILD_DIR) / "opponents" / "instances").string());
}

bool airUsable() {
    if (airFirmwareSupported()) return airFirmwareAvailable();
    return airOpponentAvailable(AirRole::Attack) || airOpponentAvailable(AirRole::Defence);
}

}  // namespace rcj
