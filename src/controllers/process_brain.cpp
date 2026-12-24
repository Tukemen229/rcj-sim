// 別のプログラムとして動く頭脳（Python など）。標準入出力で 1 行ずつ JSON をやり取りする。
// やり取りの形は docs/brain-process.md
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <map>
#include <sstream>
#include <vector>

#include "plugin_brain.h"
#include "process.h"

namespace rcj {
namespace {

namespace fs = std::filesystem;

const int kApi = 1;
const int kSetupTimeoutMs = 10000;  // 起動と準備（Python の import など）を待つ時間
const int kStepTimeoutMs = 2000;    // 1 コマの返事を待つ時間

// ---- JSON を書く ----
std::string num(double v) {
    if (!std::isfinite(v)) return "0";
    char b[32];
    std::snprintf(b, sizeof b, "%.10g", v);
    return b;
}

std::string str(const std::string& s) {
    std::string o = "\"";
    for (char c : s) {
        if (c == '"' || c == '\\') o += '\\';
        if ((unsigned char)c < 0x20) continue;
        o += c;
    }
    return o + "\"";
}

// ---- 返事の JSON を読む（{"名前": 値, ...} の 1 段だけ。値は 数字 / true / false / null / 文字 / 数字の並び） ----
struct Value {
    double number = 0;
    std::string text;
    std::vector<double> list;
};

class Reader {
public:
    explicit Reader(const std::string& s) : s_(s) {}
    bool object(std::map<std::string, Value>& out) {
        if (!eat('{')) return false;
        if (eat('}')) return true;
        do {
            std::string key;
            if (!string(key) || !eat(':')) return false;
            Value v;
            if (!value(v)) return false;
            out[key] = v;
        } while (eat(','));
        return eat('}');
    }

private:
    void space() {
        while (i_ < s_.size() && (s_[i_] == ' ' || s_[i_] == '\t' || s_[i_] == '\r' || s_[i_] == '\n')) i_++;
    }
    bool eat(char c) {
        space();
        if (i_ < s_.size() && s_[i_] == c) {
            i_++;
            return true;
        }
        return false;
    }
    bool word(const char* w) {
        space();
        size_t n = std::char_traits<char>::length(w);
        if (s_.compare(i_, n, w) != 0) return false;
        i_ += n;
        return true;
    }
    bool string(std::string& out) {
        if (!eat('"')) return false;
        while (i_ < s_.size() && s_[i_] != '"') {
            if (s_[i_] == '\\' && i_ + 1 < s_.size()) i_++;
            out += s_[i_++];
        }
        return eat('"');
    }
    bool number(double& v) {
        space();
        const char* start = s_.c_str() + i_;
        char* end = nullptr;
        v = std::strtod(start, &end);
        if (end == start) return false;
        i_ += (size_t)(end - start);
        return true;
    }
    bool value(Value& v) {
        space();
        if (i_ >= s_.size()) return false;
        char c = s_[i_];
        if (c == '"') return string(v.text);
        if (c == '[') {
            i_++;
            if (eat(']')) return true;
            do {
                Value item;
                if (!value(item)) return false;
                v.list.push_back(item.number);
            } while (eat(','));
            return eat(']');
        }
        if (word("true")) {
            v.number = 1;
            return true;
        }
        if (word("false") || word("null")) return true;
        return number(v.number);
    }
    const std::string& s_;
    size_t i_ = 0;
};

// 起動するコマンドと、そのフォルダ
void commandFor(const std::string& spec, const std::string& workDir, std::string& cmd, std::string& dir) {
    if (spec.rfind("run:", 0) == 0) {
        cmd = spec.substr(4);
        while (!cmd.empty() && cmd.front() == ' ') cmd.erase(cmd.begin());
        dir = workDir;
        return;
    }
    // .py: Python で動かす（-u は 1 行ずつすぐ送るため）。使う Python は RCJ_PYTHON で変えられる
    const char* py = std::getenv("RCJ_PYTHON");
#if defined(_WIN32)
    std::string python = py && py[0] ? py : "python";
#else
    std::string python = py && py[0] ? py : "python3";
#endif
    fs::path p = fs::absolute(spec);
    cmd = shellQuote(python) + " -u " + shellQuote(p.filename().string());
    dir = p.parent_path().string();
}

class ProcessBrain : public Controller {
public:
    bool start(const std::string& spec, const std::string& workDir, int team, bool defender, const RobotShape& shape, std::string& err) {
        std::string cmd, dir;
        commandFor(spec, workDir, cmd, dir);
        name_ = spec.rfind("run:", 0) == 0 ? cmd.substr(0, cmd.find(' ')) : fs::path(spec).stem().string();
        if (!child_.start(cmd, dir, err)) return false;
        // 準備: ロボットの情報を送り、返事（名前を入れてもよい）を待つ
        std::ostringstream o;
        o << "{\"type\":\"setup\",\"api\":" << kApi << ",\"own_goal_blue\":" << (team == 0 ? 1 : 0) << ",\"role\":"
          << str(defender ? "defender" : "attacker") << ",\"robot_radius\":" << num(shape.radius) << ",\"wheel_angle_deg\":[";
        for (size_t i = 0; i < shape.wheel_angle_deg.size(); i++) o << (i ? "," : "") << num(shape.wheel_angle_deg[i]);
        o << "],\"line_angle_deg\":[";
        for (int i = 0; i < shape.line_count; i++) o << (i ? "," : "") << num(360.0 * i / shape.line_count);
        o << "]}";
        wheels_ = (int)shape.wheel_angle_deg.size();
        std::map<std::string, Value> reply;
        if (!child_.writeLine(o.str()) || !receive(reply, kSetupTimeoutMs)) {
            err = "no reply to setup from: " + cmd;
            return false;
        }
        if (!reply["name"].text.empty()) name_ = reply["name"].text;
        return true;
    }

    const char* name() const override { return name_.c_str(); }
    int debugState() const override { return state_; }

    Command update(const SensorData& s) override {
        Command c;
        if (dead_) return c;  // 返事が来なくなった頭脳は止めておく
        std::ostringstream o;
        o << "{\"type\":\"sensors\",\"time_ms\":" << num(s.time_ms) << ",\"ball_found\":" << s.ball_found
          << ",\"ball_angle\":" << s.ball_angle << ",\"ball_strength\":" << s.ball_strength << ",\"heading_deg\":" << num(s.heading_deg)
          << ",\"line\":[";
        for (int i = 0; i < s.line_count; i++) o << (i ? "," : "") << (s.line[i] ? 1 : 0);
        o << "],\"ball_caught\":" << s.ball_caught << ",\"kick_ready\":" << s.kick_ready << ",\"own_goal_angle\":" << num(s.own_goal_angle)
          << ",\"own_goal_dist\":" << num(s.own_goal_dist) << ",\"opp_goal_angle\":" << num(s.opp_goal_angle)
          << ",\"opp_goal_dist\":" << num(s.opp_goal_dist) << ",\"cam_ball_seen\":" << s.cam_ball_seen
          << ",\"cam_ball_angle\":" << num(s.cam_ball_angle) << ",\"cam_ball_dist\":" << num(s.cam_ball_dist)
          << ",\"front_goal_seen\":" << s.front_goal_seen << ",\"front_goal_angle\":" << num(s.front_goal_angle)
          << ",\"front_goal_width_deg\":" << num(s.front_goal_width_deg) << ",\"back_goal_seen\":" << s.back_goal_seen
          << ",\"back_goal_angle\":" << num(s.back_goal_angle) << "}";
        std::map<std::string, Value> r;
        if (!child_.writeLine(o.str()) || !receive(r, kStepTimeoutMs)) {
            std::fprintf(stderr, "brain %s: stopped replying (the robot stops)\n", name_.c_str());
            dead_ = true;
            state_ = -1;
            return c;
        }
        const std::vector<double>& m = r["motor"].list;
        for (int i = 0; i < wheels_ && i < (int)m.size() && i < (int)c.motor.size(); i++) c.motor[i] = m[i];
        c.kick = r["kick"].number != 0;
        c.dribble = r["dribble"].number != 0;
        const double st = r.count("state") ? r["state"].number : -1;
        state_ = std::fabs(st) < 1e9 ? (int)st : -1;  // NaN や、int に入らない大きさなら「無し」
        return c;
    }

private:
    // 返事を 1 つ受け取る。{ で始まらない行（print() で出した文など）は、ターミナルに出して読み飛ばす
    bool receive(std::map<std::string, Value>& out, int timeoutMs) {
        // 待ち時間は、読み飛ばした行も含めた全体で数える（ログだけを出し続けるプログラムで止まらなくならないように）
        const auto until = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeoutMs);
        auto left = [&] {
            return (int)std::chrono::duration_cast<std::chrono::milliseconds>(until - std::chrono::steady_clock::now()).count();
        };
        std::string line;
        for (int ms = timeoutMs; ms > 0 && child_.readLine(line, ms); ms = left()) {
            size_t a = line.find_first_not_of(" \t");
            if (a == std::string::npos || line[a] != '{') {
                std::fprintf(stderr, "[%s] %s\n", name_.c_str(), line.c_str());
                continue;
            }
            out.clear();
            if (Reader(line).object(out)) return true;
            std::fprintf(stderr, "brain %s: could not read: %s\n", name_.c_str(), line.c_str());
            return false;
        }
        return false;
    }

    ChildProcess child_;
    std::string name_;
    int wheels_ = 4;
    int state_ = -1;
    bool dead_ = false;
};

}  // namespace

bool isProcessBrain(const std::string& path) {
    return path.rfind("run:", 0) == 0 || (path.size() > 3 && path.substr(path.size() - 3) == ".py");
}

std::unique_ptr<Controller> makeProcessBrain(const std::string& spec, const std::string& workDir, int team, bool defender,
                                             const RobotShape& shape, std::string& err) {
    std::error_code ec;
    if (spec.rfind("run:", 0) != 0 && !fs::exists(spec, ec)) {
        err = "not found: " + spec;
        return nullptr;
    }
    auto brain = std::make_unique<ProcessBrain>();
    if (!brain->start(spec, workDir, team, defender, shape, err)) return nullptr;
    return brain;
}

}  // namespace rcj
