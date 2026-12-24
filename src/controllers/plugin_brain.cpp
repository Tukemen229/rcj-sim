#include "plugin_brain.h"

#include <algorithm>
#include <cstdio>
#include <filesystem>

#include "process.h"
#include "rcj_brain.h"
#include "sim/vec2.h"

#ifndef RCJ_BUILD_DIR
#define RCJ_BUILD_DIR ""
#define RCJ_SOURCE_DIR ""
#endif

namespace rcj {
namespace {

namespace fs = std::filesystem;

// 場所 path を、フォルダ名と場所から作った番号にする（同じ名前の別のフォルダと混ざらないように）
std::string pathTag(const std::string& path) {
    fs::path p = fs::absolute(path).lexically_normal();
    std::string key = p.string();
    unsigned h = 2166136261u;  // FNV-1a
    for (unsigned char c : key) h = (h ^ c) * 16777619u;
    char tag[16];
    std::snprintf(tag, sizeof tag, "%08x", h);
    std::string name = p.filename().string();
    if (name.empty()) name = p.parent_path().filename().string();
    return name + "-" + tag;
}

// フォルダの頭脳のビルドの置き場所
fs::path projectBuildDir(const std::string& dir) {
    return fs::path(RCJ_BUILD_DIR) / "brains" / pathTag(dir);
}

// out の中の共有ライブラリ。いくつかあれば名前順で最初、無ければ空
std::string libraryIn(const fs::path& out) {
    std::error_code ec;
    fs::path found;
    for (const auto& e : fs::directory_iterator(out, ec)) {
        if (e.path().extension() != sharedLibSuffix()) continue;
        if (found.empty() || e.path().filename() < found.filename()) found = e.path();
    }
    return found.string();
}

// from の中の共有ライブラリを、全部 to へ移す
void moveLibraries(const fs::path& from, const fs::path& to) {
    std::error_code ec;
    std::vector<fs::path> libs;
    for (const auto& e : fs::directory_iterator(from, ec))
        if (e.path().extension() == sharedLibSuffix()) libs.push_back(e.path());
    fs::create_directories(to, ec);
    for (const fs::path& l : libs) fs::rename(l, to / l.filename(), ec);
}

// 版を選ぶときに git から取り出すフォルダ（頭脳がファイルなら、それがあるフォルダ）
std::string versionedDir(const std::string& path) {
    std::error_code ec;
    if (path.empty() || path.rfind("run:", 0) == 0) return "";  // 「run: コマンド」は場所が決まらない
    return fs::is_directory(path, ec) ? path : fs::path(path).parent_path().string();
}

class PluginBrain : public Controller {
public:
    bool open(const std::string& lib, std::string& err) {
        if (!lib_.open(lib, (fs::path(RCJ_BUILD_DIR) / "brains" / "instances").string(), err)) return false;
        setup_ = (void (*)(const RcjRobotInfo*))lib_.symbol("rcj_setup");
        loop_ = (void (*)(const RcjSensors*, RcjCommand*))lib_.symbol("rcj_loop");
        name_fn_ = (const char* (*)())lib_.symbol("rcj_name");
        name_ = fs::path(lib).stem().string();
        if (!setup_ || !loop_) {
            err = "rcj_setup / rcj_loop not found in " + lib;
            return false;
        }
        return true;
    }
    void setup(int team, bool defender, const RobotShape& shape) {
        RcjRobotInfo info{};
        info.api = RCJ_BRAIN_API;
        info.own_goal_blue = team == 0;
        info.role = defender ? RCJ_ROLE_DEFENDER : RCJ_ROLE_ATTACKER;
        info.robot_radius = shape.radius;
        info.wheel_count = std::min((int)shape.wheel_angle_deg.size(), RCJ_MAX_WHEELS);
        for (int i = 0; i < info.wheel_count; i++) info.wheel_angle_deg[i] = shape.wheel_angle_deg[i];
        info.line_count = std::min(shape.line_count, RCJ_MAX_LINE);
        for (int i = 0; i < info.line_count; i++) info.line_angle_deg[i] = 360.0 * i / shape.line_count;
        setup_(&info);
        const char* n = name_fn_ ? name_fn_() : nullptr;  // 名前は役割で変わることがあるので、役割を教えてから読む
        if (n && n[0]) name_ = n;
    }

    const char* name() const override { return name_.c_str(); }
    int debugState() const override { return state_; }

    Command update(const SensorData& s) override {
        RcjSensors in{};
        in.time_ms = s.time_ms;
        in.ball_found = s.ball_found;
        in.ball_angle = s.ball_angle;
        in.ball_strength = s.ball_strength;
        in.heading_deg = s.heading_deg;
        for (int i = 0; i < s.line_count && i < RCJ_MAX_LINE; i++) in.line[i] = s.line[i];
        in.ball_caught = s.ball_caught;
        in.kick_ready = s.kick_ready;
        in.own_goal_angle = s.own_goal_angle;
        in.own_goal_dist = s.own_goal_dist;
        in.opp_goal_angle = s.opp_goal_angle;
        in.opp_goal_dist = s.opp_goal_dist;
        in.cam_ball_seen = s.cam_ball_seen;
        in.cam_ball_angle = s.cam_ball_angle;
        in.cam_ball_dist = s.cam_ball_dist;
        in.front_goal_seen = s.front_goal_seen;
        in.front_goal_angle = s.front_goal_angle;
        in.front_goal_width_deg = s.front_goal_width_deg;
        in.back_goal_seen = s.back_goal_seen;
        in.back_goal_angle = s.back_goal_angle;

        RcjCommand out{};
        out.state = -1;
        loop_(&in, &out);

        Command c;
        for (int i = 0; i < s.wheel_count && i < RCJ_MAX_WHEELS; i++) c.motor[i] = out.motor[i];
        c.kick = out.kick != 0;
        c.dribble = out.dribble != 0;
        state_ = out.state;
        return c;
    }

private:
    PrivateLib lib_;
    void (*setup_)(const RcjRobotInfo*) = nullptr;
    void (*loop_)(const RcjSensors*, RcjCommand*) = nullptr;
    const char* (*name_fn_)() = nullptr;
    std::string name_;
    int state_ = -1;
};

}  // namespace

bool isBrainProject(const std::string& path) {
    std::error_code ec;
    return fs::is_directory(path, ec) && fs::exists(fs::path(path) / "CMakeLists.txt", ec);
}

bool buildBrainProject(const std::string& dir, std::string& log) {
    log.clear();
    if (std::string(RCJ_BUILD_DIR).empty()) {
        log = "build directory is unknown\n";
        return false;
    }
    std::string args = "-DRCJ_SIM_DIR=" + shellQuote(RCJ_SOURCE_DIR);
    // 頭脳の名前を変えると、前の名前の共有ライブラリが残って、そちらを読み込んでしまう。
    // 前のものをよけてから作り、失敗したら戻す（前の版のまま動けるように）
    const fs::path out = projectBuildDir(dir) / "rcj_brain", before = projectBuildDir(dir) / "rcj_brain_before";
    std::error_code ec;
    if (!libraryIn(out).empty()) {
        fs::remove_all(before, ec);
        moveLibraries(out, before);
    }
    if (cmakeBuild(fs::absolute(dir).string(), projectBuildDir(dir).string(), args, log) && !libraryIn(out).empty()) {
        fs::remove_all(before, ec);
        return true;
    }
    moveLibraries(before, out);
    fs::remove(before, ec);  // 空になったときだけ消える（戻せなかったものがあれば残す）
    return false;
}

std::string brainLibrary(const std::string& path) {
    if (!isBrainProject(path)) return path;
    // cmake/RcjBrain.cmake の rcj_add_brain() が、できた共有ライブラリを rcj_brain/ に置く。作り直している間は、よけてある前のもの
    const std::string lib = libraryIn(projectBuildDir(path) / "rcj_brain");
    return lib.empty() ? libraryIn(projectBuildDir(path) / "rcj_brain_before") : lib;
}

std::vector<GitVersion> listBrainVersions(const std::string& path, int maxCommits) {
    std::string dir = versionedDir(path);
    return dir.empty() ? std::vector<GitVersion>{} : listGitVersions(dir, maxCommits);
}

bool buildBrainVersion(const std::string& path, const std::string& ref, std::string& commit, std::string& versionPath,
                       std::string& log) {
    log.clear();
    versionPath.clear();
    std::string dir = versionedDir(path);
    commit = dir.empty() ? "" : gitCommit(dir, ref);
    if (commit.empty()) {
        log = "unknown version: " + ref + " (" + path + ")\n";
        return false;
    }
    fs::path root = fs::path(RCJ_BUILD_DIR) / "brain_versions" / pathTag(path) / commit.substr(0, 12);
    // つなぎ役は隣のフォルダの実機プログラム（PROJECT ../robot など）を使うので、リポジトリ全体を取り出す
    std::string tree = extractGitVersion(dir, commit, root.string(), log, true);
    if (tree.empty()) return false;
    std::error_code ec;
    std::string p = fs::is_directory(path, ec) ? tree : (fs::path(tree) / fs::path(path).filename()).string();
    if (!fs::exists(p, ec)) {
        log += fs::path(path).filename().string() + " not found in " + ref + "\n";
        return false;
    }
    std::string l;
    if (isBrainProject(p) && !buildBrainProject(p, l)) {
        log += l;
        return false;
    }
    log += l;
    versionPath = p;
    return true;
}

std::unique_ptr<Controller> makePluginBrain(const std::string& path, int team, bool defender, const RobotShape& shape,
                                            std::string* err, const std::string& workDir) {
    std::string e;
    if (isProcessBrain(path)) {
        if (auto b = makeProcessBrain(path, workDir, team, defender, shape, e)) return b;
        std::fprintf(stderr, "brain: %s\n", e.c_str());
        if (err) *err = e;
        return nullptr;
    }
    std::string lib = brainLibrary(path);
    std::error_code ec;
    auto brain = std::make_unique<PluginBrain>();
    if (!isBrainProject(path) && !fs::exists(path, ec)) e = "not found: " + path;
    else if (lib.empty() || !fs::exists(lib, ec)) e = "not built yet: " + path;
    else if (brain->open(lib, e)) {
        brain->setup(team, defender, shape);
        return brain;
    }
    std::fprintf(stderr, "brain: %s\n", e.c_str());
    if (err) *err = e;
    return nullptr;
}

}  // namespace rcj
