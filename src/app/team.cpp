#include "team.h"

#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <vector>

#include "controllers/air_loader.h"

namespace rcj {
namespace {

namespace fs = std::filesystem;

std::string trim(const std::string& s) {
    size_t a = s.find_first_not_of(" \t\r"), b = s.find_last_not_of(" \t\r");
    return a == std::string::npos ? "" : s.substr(a, b - a + 1);
}

// 数字 1 つ。読めなければ false
bool number(const std::string& s, double& v) {
    char* end = nullptr;
    v = std::strtod(s.c_str(), &end);
    return end != s.c_str() && trim(end).empty();
}

// 空白かカンマで区切った数字の並び
bool numbers(const std::string& s, std::vector<double>& out) {
    out.clear();
    std::string t = s;
    for (char& c : t) if (c == ',') c = ' ';
    std::istringstream in(t);
    std::string w;
    while (in >> w) {
        double v;
        if (!number(w, v)) return false;
        out.push_back(v);
    }
    return true;
}

const char* kShapeKeys[] = {"diameter_cm", "mass_kg", "wheels_deg", "wheel_dist_cm", "line_sensors",
                            "line_ring_cm", "pocket_width_cm", "pocket_depth_cm", "grip",
                            "max_speed_mps", "accel_mps2", "brake_mps2", "kick_speed_mps", "delay_ms", "cam_delay_ms", "dribble_accel_mps2",
                            "front_cam_fov_deg", "back_cam_fov_deg"};

std::string fmt(double v) {
    char b[32];
    std::snprintf(b, sizeof b, "%.4g", v);
    return b;
}

// 1 台ぶんの形と速さの行
std::vector<std::string> shapeLines(const RobotSetup& rs) {
    const RobotShape& sh = rs.shape;
    std::vector<std::string> out;
    if (rs.custom_shape) {
        out.push_back("diameter_cm = " + fmt(sh.radius * 200));
        out.push_back("mass_kg = " + fmt(sh.mass));
        std::string w;
        for (double a : sh.wheel_angle_deg) w += (w.empty() ? "" : " ") + fmt(a);
        out.push_back("wheels_deg = " + w);
        out.push_back("wheel_dist_cm = " + fmt(sh.wheel_dist * 100));
        out.push_back("line_sensors = " + std::to_string(sh.line_count));
        out.push_back("line_ring_cm = " + fmt(sh.line_ring_radius * 100));
        if (sh.hasPocket()) {
            out.push_back("pocket_width_cm = " + fmt(sh.pocket_width * 100));
            out.push_back("pocket_depth_cm = " + fmt(sh.pocket_depth * 100));
        }
        if (sh.grip > 0) out.push_back("grip = " + fmt(sh.grip));
    }
    if (rs.max_wheel_speed > 0) out.push_back("max_speed_mps = " + fmt(rs.max_wheel_speed));
    if (rs.max_accel > 0) out.push_back("accel_mps2 = " + fmt(rs.max_accel));
    if (rs.max_brake > 0) out.push_back("brake_mps2 = " + fmt(rs.max_brake));
    if (rs.kick_speed > 0) out.push_back("kick_speed_mps = " + fmt(rs.kick_speed));
    if (rs.delay >= 0) out.push_back("delay_ms = " + fmt(rs.delay * 1000));
    if (rs.dribble_accel > 0) out.push_back("dribble_accel_mps2 = " + fmt(rs.dribble_accel));
    if (rs.cam_delay > 0) out.push_back("cam_delay_ms = " + fmt(rs.cam_delay * 1000));
    if (rs.front_cam_fov > 0) out.push_back("front_cam_fov_deg = " + fmt(rs.front_cam_fov));
    if (rs.back_cam_fov > 0) out.push_back("back_cam_fov_deg = " + fmt(rs.back_cam_fov));
    return out;
}

// brain の値（場所は、ファイルからの相対で書けるならそうする）
std::string brainValue(const TeamBrain& t, int role, const fs::path& base) {
    // 組み立て済みの AIR の版だけを書く（開発用の git の版は、ほかの PC では選べないので書かない）
    if (t.kind == Brain::Air) return isAirOpponentVersion(t.commit[role]) ? "air@" + t.commit[role] : "air";
    const std::string& p = t.plugin[role];
    if (t.kind != Brain::Plugin || p.empty()) return "sample";
    if (p.rfind("run:", 0) == 0) return p;
    std::error_code ec;
    fs::path rel = fs::relative(p, base, ec);
    return ec || rel.empty() ? p : rel.generic_string();
}

}  // namespace

// keep: 前からあるファイルの、メモや name・brain の行を残す
static bool writeTeamFile(const std::string& path, const TeamBrain& team, std::string& err, bool keep) {
    std::vector<std::string> lines;
    std::error_code ec;
    const fs::path base = fs::absolute(path).parent_path();
    // 「run: コマンド」は設定ファイルのフォルダで動くので、別のフォルダに書くと動かなくなる
    const bool runs = team.kind == Brain::Plugin && (team.plugin[0].rfind("run:", 0) == 0 || team.plugin[1].rfind("run:", 0) == 0);
    if (runs && !team.dir.empty() && fs::weakly_canonical(base, ec) != fs::weakly_canonical(team.dir, ec)) {
        err = "「run:」の頭脳は、元のフォルダでしか動きません。ここに保存してください: " + team.dir;
        return false;
    }
    if (keep && fs::exists(path, ec)) {
        std::ifstream in(path);
        std::string line;
        while (std::getline(in, line)) {
            if (!line.empty() && line.back() == '\r') line.pop_back();
            std::string body = trim(line.substr(0, line.find('#')));
            std::string key = trim(body.substr(0, body.find('=')));
            bool managed = body.find('=') != std::string::npos && key == "double_attacker";
            for (const char* k : kShapeKeys) managed = managed || (body.find('=') != std::string::npos && key == k);
            if (!managed) lines.push_back(line);
        }
    } else {
        lines.push_back("# rcj-sim のチームの設定ファイル（書き方は docs/team-file.md）");
        if (!team.name.empty()) lines.push_back("name = " + team.name);
        std::string a = brainValue(team, 0, base), d = brainValue(team, 1, base);
        if (a == d) lines.push_back("brain = " + a);
        lines.push_back("");
        lines.push_back("[attacker]");
        if (a != d) lines.push_back("brain = " + a);
        lines.push_back("");
        lines.push_back("[defender]");
        if (a != d) lines.push_back("brain = " + d);
    }
    // ダブルアタッカーは、最初の区切りの前（チーム全体の設定）に書く
    if (team.double_attacker) {
        auto first = std::find_if(lines.begin(), lines.end(), [](const std::string& l) { return !trim(l).empty() && trim(l).front() == '['; });
        lines.insert(first, "double_attacker = yes");
    }
    // 区切りが無ければ足し、それぞれのすぐ下に形と速さの行を入れる
    const char* sections[2] = {"[attacker]", "[defender]"};
    for (int r = 0; r < 2; r++) {
        auto it = std::find_if(lines.begin(), lines.end(), [&](const std::string& l) { return trim(l) == sections[r]; });
        if (it == lines.end()) {
            lines.push_back("");
            lines.push_back(sections[r]);
            it = lines.end() - 1;
        }
        std::vector<std::string> add = shapeLines(team.robot[r]);
        lines.insert(it + 1, add.begin(), add.end());
    }
    std::ofstream out(path);
    if (!out) {
        err = "書き込めません: " + path;
        return false;
    }
    for (const std::string& l : lines) out << l << "\n";
    return true;
}

bool saveTeamFile(const std::string& path, const TeamBrain& team, std::string& err) { return writeTeamFile(path, team, err, true); }

bool exportTeamFile(const std::string& path, const TeamBrain& team, std::string& err) { return writeTeamFile(path, team, err, false); }

bool saveTeamAs(const std::string& path, const std::string& current, const TeamBrain& team, std::string& err) {
    std::error_code ec;
    const bool same = !current.empty() && fs::weakly_canonical(path, ec) == fs::weakly_canonical(current, ec);
    return writeTeamFile(path, team, err, same);
}

std::string teamSavePath(const std::string& picked, std::string& err) {
    if (picked.empty() || fs::path(picked).extension() == ".team") return picked;
    const std::string path = picked + ".team";
    std::error_code ec;
    if (!fs::exists(path, ec)) return path;
    err = "同じ名前のファイルがもうあります: " + fs::path(path).filename().string();
    return "";
}

bool loadTeamFile(const std::string& path, TeamBrain& out, std::string& err) {
    std::ifstream f(path);
    if (!f) {
        err = "ファイルを開けません: " + path;
        return false;
    }
    const fs::path base = fs::absolute(path).parent_path();
    RobotSetup robot[2];
    for (RobotSetup& r : robot) r.shape = World().defaultShape();
    std::string brain[2] = {"sample", "sample"};
    std::string name;
    bool doubleAttacker = false;

    // 区切り: 先頭（両方の機体）、[attacker]、[defender]
    int section = -1;  // -1 = 両方、0 = アタッカー、1 = ディフェンス
    std::string line;
    for (int no = 1; std::getline(f, line); no++) {
        size_t hash = line.find('#');
        if (hash != std::string::npos) line = line.substr(0, hash);
        line = trim(line);
        if (line.empty()) continue;
        auto fail = [&](const std::string& why) {
            err = std::to_string(no) + " 行目: " + why;
            return false;
        };
        if (line.front() == '[') {
            if (line == "[attacker]") section = 0;
            else if (line == "[defender]") section = 1;
            else return fail("区切りは [attacker] か [defender] だけです（" + line + "）");
            continue;
        }
        size_t eq = line.find('=');
        if (eq == std::string::npos) return fail("「名前 = 値」の形になっていません");
        std::string key = trim(line.substr(0, eq)), val = trim(line.substr(eq + 1));
        if (val.empty()) return fail(key + " の値がありません");

        if (key == "name") {
            if (section != -1) return fail("name は [attacker] などの前に書きます");
            name = val;
            continue;
        }
        if (key == "double_attacker") {
            if (section != -1) return fail("double_attacker は [attacker] などの前に書きます");
            if (val != "yes" && val != "no") return fail("double_attacker は yes か no です（" + val + "）");
            doubleAttacker = val == "yes";
            continue;
        }
        // ここから先は、書いた区切りの機体（先頭なら両方）に効く
        std::vector<int> roles = section < 0 ? std::vector<int>{0, 1} : std::vector<int>{section};
        if (key == "brain") {
            for (int r : roles) brain[r] = val;
            continue;
        }
        if (key == "wheels_deg") {
            std::vector<double> a;
            if (!numbers(val, a) || a.size() < 2 || a.size() > 8) return fail("wheels_deg は 2〜8 個の角度を並べます");
            for (int r : roles) {
                robot[r].shape.wheel_angle_deg = a;
                robot[r].custom_shape = true;
            }
            continue;
        }
        double v;
        if (!number(val, v)) return fail(key + " の値が数字ではありません（" + val + "）");
        auto range = [&](double lo, double hi) { return v >= lo && v <= hi; };
        for (int r : roles) {
            RobotSetup& rs = robot[r];
            RobotShape& sh = rs.shape;
            bool shapeKey = true;
            if (key == "diameter_cm") {
                if (!range(5, 30)) return fail("diameter_cm は 5〜30 です（ルールの上限は 22）");
                sh.radius = v / 200.0;
            } else if (key == "mass_kg") {
                if (!range(0.1, 5)) return fail("mass_kg は 0.1〜5 です");
                sh.mass = v;
            } else if (key == "wheel_dist_cm") {
                if (!range(1, 15)) return fail("wheel_dist_cm は 1〜15 です");
                sh.wheel_dist = v / 100.0;
            } else if (key == "line_sensors") {
                if (!range(0, 64) || v != (int)v) return fail("line_sensors は 0〜64 の整数です");
                sh.line_count = (int)v;
            } else if (key == "line_ring_cm") {
                if (!range(0, 15)) return fail("line_ring_cm は 0〜15 です");
                sh.line_ring_radius = v / 100.0;
            } else if (key == "pocket_width_cm") {
                if (!range(0, 20)) return fail("pocket_width_cm は 0〜20 です");
                sh.pocket_width = v / 100.0;
            } else if (key == "pocket_depth_cm") {
                if (!range(0, 10)) return fail("pocket_depth_cm は 0〜10 です");
                sh.pocket_depth = v / 100.0;
            } else if (key == "grip") {
                if (!range(0, 3)) return fail("grip は 0〜3 です（0 = 滑らない）");
                sh.grip = v;
            } else {
                shapeKey = false;
                if (key == "max_speed_mps") {
                    if (!range(0.1, 6)) return fail("max_speed_mps は 0.1〜6 です");
                    rs.max_wheel_speed = v;
                } else if (key == "accel_mps2") {
                    if (!range(0.5, 50)) return fail("accel_mps2 は 0.5〜50 です");
                    rs.max_accel = v;
                } else if (key == "brake_mps2") {
                    if (!range(0.5, 50)) return fail("brake_mps2 は 0.5〜50 です");
                    rs.max_brake = v;
                } else if (key == "kick_speed_mps") {
                    if (!range(0.1, 10)) return fail("kick_speed_mps は 0.1〜10 です");
                    rs.kick_speed = v;
                } else if (key == "delay_ms") {
                    if (!range(0, 500)) return fail("delay_ms は 0〜500 です");
                    rs.delay = v / 1000;
                } else if (key == "dribble_accel_mps2") {
                    if (!range(0, 200)) return fail("dribble_accel_mps2 は 0〜200 です（0 = 上限なし）");
                    rs.dribble_accel = v;
                } else if (key == "cam_delay_ms") {
                    if (!range(0, 500)) return fail("cam_delay_ms は 0〜500 です");
                    rs.cam_delay = v / 1000;
                } else if (key == "front_cam_fov_deg") {
                    if (!range(10, 180)) return fail("front_cam_fov_deg は 10〜180 です");
                    rs.front_cam_fov = v;
                } else if (key == "back_cam_fov_deg") {
                    if (!range(10, 270)) return fail("back_cam_fov_deg は 10〜270 です");
                    rs.back_cam_fov = v;
                } else {
                    return fail("知らない名前です（" + key + "）");
                }
            }
            if (shapeKey) rs.custom_shape = true;
        }
    }

    // 頭脳: sample / air / 場所。air は AIR の実機プログラムなので、2 台とも air にする
    TeamBrain t;
    bool isAir[2];
    for (int r = 0; r < 2; r++) {
        isAir[r] = brain[r] == "air" || brain[r].rfind("air@", 0) == 0;
        if (!isAir[r] || brain[r] == "air") continue;
        t.commit[r] = brain[r].substr(4);
        if (!isAirOpponentVersion(t.commit[r])) {
            err = "air@ の後ろは、版の年と月です（例: air@2026-12）: " + brain[r];
            return false;
        }
    }
    const bool air = isAir[0] || isAir[1];
    bool plugin = false;
    for (int r = 0; r < 2; r++) {
        if (brain[r] == "sample" || isAir[r]) continue;
        plugin = true;
        if (brain[r].rfind("run:", 0) == 0) {  // コマンドはそのまま（設定ファイルのフォルダで動かす）
            t.plugin[r] = brain[r];
            continue;
        }
        fs::path p(brain[r]);
        t.plugin[r] = (p.is_absolute() ? p : (base / p)).lexically_normal().string();
    }
    if (air && !(isAir[0] && isAir[1])) {
        err = "brain = air は、アタッカーとディフェンスの両方に書きます";
        return false;
    }
    t.kind = air ? Brain::Air : plugin ? Brain::Plugin : Brain::Sample;
    t.robot[0] = robot[0];
    t.robot[1] = robot[1];
    t.name = name;
    t.double_attacker = doubleAttacker;
    t.dir = base.string();
    out = t;
    return true;
}

TeamBrain airOpponentTeam(const std::string& version, const std::string& dir) {
    TeamBrain t;
    std::string err;
    if (!loadTeamFile((fs::path(dir) / "air.team").string(), t, err)) t = TeamBrain();
    t.kind = Brain::Air;
    t.commit[0] = t.commit[1] = version;
    return t;
}

}  // namespace rcj
