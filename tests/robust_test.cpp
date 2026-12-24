// うまくいかないとき（途中の失敗・変な値・変わった名前）に、壊れたり固まったりしないかの確認。
// 名前を付けて動かすと、その 1 つだけを確かめる: robust_test update_retry
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iterator>
#include <limits>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "app/air_setup.h"
#include "app/dialog_command.h"
#include "app/local_settings.h"
#include "app/number_input.h"
#include "app/scenario.h"
#include "app/swap_sides.h"
#include "app/team.h"
#include "controllers/drive.h"
#include "controllers/git_version.h"
#include "controllers/plugin_brain.h"
#include "controllers/process.h"
#include "controllers/self_update.h"

#if defined(_WIN32)
#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#include <windows.h>
#else
#include <signal.h>
#endif

using namespace rcj;
namespace fs = std::filesystem;

static int failures = 0;
#define CHECK(cond)                                                     \
    do {                                                                \
        if (!(cond)) {                                                  \
            std::printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond); \
            failures++;                                                 \
        }                                                               \
    } while (0)

// テスト 1 つぶんの、空の置き場所（終わったら消す）
struct TempDir {
    fs::path path;
    explicit TempDir(const std::string& name) : path(fs::temp_directory_path() / ("rcj_robust_" + name)) {
        std::error_code ec;
        fs::remove_all(path, ec);
        fs::create_directories(path);
    }
    ~TempDir() {
        std::error_code ec;
        fs::remove_all(path, ec);  // Windows で git の読み取り専用のファイルが残っても止まらない
    }
};

static void write(const fs::path& p, const std::string& text) {
    fs::create_directories(p.parent_path());
    std::ofstream(p, std::ios::binary) << text;
}

static std::string read(const fs::path& p) {
    std::ifstream in(p, std::ios::binary);
    return std::string((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
}

static std::string git(const fs::path& dir) {
    return "git -C " + shellQuote(dir.string()) + " -c user.name=t -c user.email=t@example.com ";
}

// dir を git の倉庫にして、中身を全部保存する
static void commitAll(const fs::path& dir) {
    std::string log, g = git(dir);
    if (!fs::exists(dir / ".git")) CHECK(runCommand(g + "init -q -b main", log));
    CHECK(runCommand(g + "add -A", log));
    CHECK(runCommand(g + "commit -q -m test", log));
}

static void setEnv(const char* name, const char* value) {
#if defined(_WIN32)
    _putenv_s(name, value);
#else
    if (*value) setenv(name, value, 1);
    else unsetenv(name);
#endif
}

static bool hasPython() {
#if defined(_WIN32)
    return !captureCommand("python --version").empty();
#else
    return !captureCommand("python3 --version").empty();
#endif
}

static const std::vector<std::pair<std::string, std::function<void()>>> kTests = {
    {"update_retry", [] {  // 取り込んだあとの作り直しに失敗したら、次に調べたときも「作り直しが必要」と分かる
         TempDir t("update_retry");
         write(t.path / "origin" / "a.txt", "1\n");
         commitAll(t.path / "origin");
         const std::string mine = (t.path / "mine").string();
         std::string log;
         CHECK(runCommand("git clone -q " + shellQuote((t.path / "origin").string()) + " " + shellQuote(mine), log));
         CHECK(!checkForUpdate(mine).needsBuild);  // 入れたばかり
         write(t.path / "origin" / "a.txt", "2\n");
         commitAll(t.path / "origin");
         CHECK(pullUpdate(mine, log));
         UpdateCheck c = checkForUpdate(mine);  // 作り直せないまま、調べ直した
         CHECK(c.behind == 0 && c.needsBuild);
         updateBuilt(mine);  // 作り直せた
         CHECK(!checkForUpdate(mine).needsBuild);
         write(fs::path(mine) / "a.txt", "mine\n");  // 取り込めなかったときは、作り直しも要らない
         CHECK(!pullUpdate(mine, log) && !checkForUpdate(mine).needsBuild);
     }},
    {"bundled_example", [] {  // git に入っているお手本は上書きさせない。同じフォルダに自分で作ったファイルはよい
         TempDir t("bundled");
         write(t.path / "examples" / "teams" / "example.team", "name = E\n");
         write(t.path / "team.team", "name = X\n");  // examples の外は、git に入っていても自分のもの
         commitAll(t.path);
         write(t.path / "examples" / "teams" / "mine.team", "name = M\n");
         const std::string repo = t.path.string();
         CHECK(isBundledExample((t.path / "examples" / "teams" / "example.team").string(), repo));
         CHECK(isBundledExample((t.path / "examples" / "teams" / ".." / "teams" / "example.team").string(), repo));
         CHECK(!isBundledExample((t.path / "examples" / "teams" / "mine.team").string(), repo));
         CHECK(!isBundledExample((t.path / "examples" / "teams" / "new.team").string(), repo));
         CHECK(!isBundledExample((t.path / "team.team").string(), repo));
         CHECK(!isBundledExample("", repo));
     }},
    {"swap_sides", [] {  // 連続対戦で色を入れ替えるとき、チームの設定が 1 つも元の色に残らない
         struct Sides {  // viewer_main.cpp の Ui のうち、チームごと・機体ごとの設定
             int brain[2] = {1, 2}, pick[2] = {1, 2}, brainPick[2] = {1, 2}, robot[2] = {1, 2}, airSetup[2] = {1, 2};
             std::string plugin[2] = {"a", "b"}, teamTitle[2] = {"a", "b"}, teamFile[2] = {"a", "b"}, brainDir[2] = {"a", "b"};
             bool doubleAttacker[2] = {true, false};
             bool matchOn[4] = {true, false, true, true};
             double robotSpeed[4] = {1, 2, 3, 4}, robotAccel[4] = {1, 2, 3, 4}, robotKick[4] = {1, 2, 3, 4};
         } m;
         swapSides(m);
         CHECK(m.brain[0] == 2 && m.pick[0] == 2 && m.brainPick[0] == 2 && m.robot[0] == 2 && m.airSetup[0] == 2 && m.plugin[0] == "b" && m.teamTitle[0] == "b");
         CHECK(!m.doubleAttacker[0] && m.doubleAttacker[1]);
         CHECK(m.teamFile[0] == "b" && m.teamFile[1] == "a" && m.brainDir[0] == "b" && m.brainDir[1] == "a");
         CHECK(m.matchOn[0] && m.matchOn[1] && m.matchOn[2] && !m.matchOn[3]);
         CHECK(m.robotSpeed[0] == 3 && m.robotAccel[1] == 4 && m.robotKick[2] == 1);
     }},
    {"export_overwrites", [] {  // 「書き出す」で前からあるファイルに上書きしたら、頭脳とチーム名も新しくなる
         TempDir t("export");
         const std::string path = (t.path / "my.team").string();
         write(path, "name = Old\nbrain = sample\n");
         TeamBrain team(Brain::Plugin);
         team.name = "New";
         team.plugin[0] = team.plugin[1] = (t.path / "brain.py").string();
         std::string err;
         CHECK(exportTeamFile(path, team, err));
         TeamBrain back;
         CHECK(loadTeamFile(path, back, err));
         CHECK(back.name == "New" && back.kind == Brain::Plugin && fs::path(back.plugin[0]).filename() == "brain.py");
     }},
    {"renamed_brain", [] {  // 頭脳の名前（rcj_add_brain の 1 つ目）を変えて作り直したら、新しいほうを読み込む。失敗したら前のまま
         TempDir t("renamed");
         const fs::path dir = t.path / "brain";
         auto cmake = [&](const std::string& name) {
             write(dir / "CMakeLists.txt", "cmake_minimum_required(VERSION 3.16)\nproject(b LANGUAGES CXX)\n"
                                           "include(${RCJ_SIM_DIR}/cmake/RcjBrain.cmake)\nrcj_add_brain(" + name + " brain.cpp)\n");
         };
         write(dir / "brain.cpp", "#include <rcj_brain.h>\nRCJ_EXPORT void rcj_setup(const RcjRobotInfo*) {}\n"
                                  "RCJ_EXPORT void rcj_loop(const RcjSensors*, RcjCommand*) {}\n");
         std::string log;
         auto built = [&] { return fs::path(brainLibrary(dir.string())).stem().string(); };
         cmake("aaa_old");
         CHECK(buildBrainProject(dir.string(), log) && built().find("aaa_old") != std::string::npos);
         cmake("zzz_new");
         CHECK(buildBrainProject(dir.string(), log) && built().find("zzz_new") != std::string::npos);
         std::this_thread::sleep_for(std::chrono::milliseconds(1100));  // 時刻を 1 秒単位で見るビルドの道具でも、変更に気づくように
         write(dir / "brain.cpp", "#error broken\n");
         CHECK(!buildBrainProject(dir.string(), log) && built().find("zzz_new") != std::string::npos);  // 前の版が残っている
         const std::string lib = brainLibrary(dir.string());
         std::error_code ec;
         const fs::path out = fs::path(lib).parent_path();
         CHECK(!fs::exists(out.parent_path() / "rcj_brain_before", ec));  // 戻したあとに、空のフォルダを残さない
         // 作り直している間（前のものをよけてある間）にやり直しても、前の版で動ける
         fs::rename(out, out.parent_path() / "rcj_brain_before", ec);
         CHECK(!ec && built().find("zzz_new") != std::string::npos);
         if (!lib.empty()) fs::remove_all(fs::path(lib).parent_path().parent_path(), ec);
     }},
    {"version_with_neighbour", [] {  // つなぎ役のフォルダの版を選んだら、隣の実機プログラムも同じ版が使われる
         TempDir t("neighbour");
         const fs::path sim = t.path / "sim";
         write(sim / "CMakeLists.txt", "cmake_minimum_required(VERSION 3.16)\nproject(b LANGUAGES C CXX)\n"
                                       "include(${RCJ_SIM_DIR}/cmake/RcjFirmware.cmake)\n"
                                       "rcj_add_firmware_brain(neighbour PROJECT ../robot BRIDGE bridge.cpp)\n");
         write(sim / "bridge.cpp", "#include <rcj_firmware.h>\nconst char* robotName();\n"
                                   "RCJ_EXPORT void rcj_setup(const RcjRobotInfo*) {}\n"
                                   "RCJ_EXPORT void rcj_loop(const RcjSensors*, RcjCommand*) {}\n"
                                   "RCJ_EXPORT const char* rcj_name() { return robotName(); }\n");
         const fs::path robot = t.path / "robot" / "src" / "main.cpp";
         write(robot, "const char* robotName() { return \"Old Robot\"; }\n");
         commitAll(t.path);
         write(robot, "const char* robotName() { return \"New Robot\"; }\n");  // いまのファイルは変わっている
         std::string commit, path, log;
         const bool ok = buildBrainVersion(sim.string(), "main", commit, path, log);
         CHECK(ok);
         if (!ok) std::printf("%s", log.c_str());
         auto b = ok ? makePluginBrain(path, 0, false, World().defaultShape()) : nullptr;
         CHECK(b && std::string(b->name()) == "Old Robot");
     }},
    {"firmware_subfolders", [] {  // 実機プログラムの src/ や lib/名前/src/ の中を、さらにフォルダで分けていてもビルドできる
         TempDir t("subfolders");
         const fs::path sim = t.path / "sim", robot = t.path / "robot";
         write(sim / "CMakeLists.txt", "cmake_minimum_required(VERSION 3.16)\nproject(b LANGUAGES C CXX)\n"
                                       "include(${RCJ_SIM_DIR}/cmake/RcjFirmware.cmake)\n"
                                       "rcj_add_firmware_brain(subfolders PROJECT ../robot BRIDGE bridge.cpp)\n");
         write(sim / "bridge.cpp", "#include <rcj_firmware.h>\nconst char* robotName();\n"
                                   "RCJ_EXPORT void rcj_setup(const RcjRobotInfo*) {}\n"
                                   "RCJ_EXPORT void rcj_loop(const RcjSensors*, RcjCommand*) {}\n"
                                   "RCJ_EXPORT const char* rcj_name() { return robotName(); }\n");
         write(robot / "src" / "main.cpp", "const char* partName();\nint util();\n"
                                           "const char* robotName() { return util() == 7 ? partName() : \"?\"; }\n");
         write(robot / "src" / "parts" / "part.cpp", "const char* partName() { return \"Parts\"; }\n");
         write(robot / "lib" / "Util" / "src" / "deep" / "util.cpp", "int util() { return 7; }\n");
         write(robot / "lib" / "Util" / "examples" / "demo.cpp", "#error examples are not built\n");
         std::string log;
         const bool ok = buildBrainProject(sim.string(), log);
         CHECK(ok);
         auto b = ok ? makePluginBrain(sim.string(), 0, false, World().defaultShape()) : nullptr;
         CHECK(b && std::string(b->name()) == "Parts");
         std::error_code ec;
         const std::string lib = brainLibrary(sim.string());
         if (!lib.empty()) fs::remove_all(fs::path(lib).parent_path().parent_path(), ec);
     }},
    {"extract_failure", [] {  // git からの取り出しが失敗したら、壊れたまま「済み」にしない。直ったら取り出せる
         TempDir t("extract");
         const fs::path repo = t.path / "repo";
         write(repo / "brain.py", "print('x')\n");
         commitAll(repo);
         const std::string commit = gitCommit(repo.string(), "main");
         const std::string blob = captureCommand(git(repo) + "rev-parse main:brain.py");
         CHECK(blob.size() == 40);
         if (blob.size() != 40) return;
         const fs::path object = repo / ".git" / "objects" / blob.substr(0, 2) / blob.substr(2);
         fs::rename(object, t.path / "away");  // 中身が足りないリポジトリ
         std::string log;
         const std::string root = (t.path / "out").string();
         CHECK(extractGitVersion(repo.string(), commit, root, log, true).empty());
         fs::rename(t.path / "away", object);
         const std::string tree = extractGitVersion(repo.string(), commit, root, log, true);
         CHECK(!tree.empty() && fs::exists(fs::path(tree) / "brain.py"));
     }},
    {"nan_command", [] {  // 頭脳が計算できない数（NaN・無限大）を返しても、ロボットの位置は壊れず、次の正しい指令で動く
         const double nan = std::numeric_limits<double>::quiet_NaN(), inf = std::numeric_limits<double>::infinity();
         World w;
         w.ball.pos = {0.0, 0.8};
         w.addRobot(0, {-0.5, 0}, std::make_unique<FnController>([=](const SensorData& s) {
             Command c = omniDrive(0, 150, 0);
             if (s.time_ms < 100) c.motor[0] = c.motor[2] = nan;
             if (s.time_ms < 50) c.motor[1] = inf;
             return c;
         }), "T");
         for (int i = 0; i < 1000; i++) w.step(0.001);
         CHECK(std::isfinite(w.robots[0].pos.x) && std::isfinite(w.robots[0].theta) && w.robots[0].pos.x > -0.4);
     }},
    {"odd_state", [] {  // 状態の番号が、数にならない値や大きすぎる値なら「無し」（-1）にする
         if (captureCommand("python3 --version").empty()) return;
         TempDir t("state");
         write(t.path / "b.py", "import sys\nsys.stdin.readline()\nprint('{}', flush=True)\n"
                                "for v in ('NaN', '1e300', '7'):\n    sys.stdin.readline()\n    print('{\"state\": %s}' % v, flush=True)\n");
         auto b = makePluginBrain((t.path / "b.py").string(), 0, false, World().defaultShape());
         CHECK(b != nullptr);
         if (!b) return;
         for (int want : {-1, -1, 7}) {
             b->update(SensorData());
             CHECK(b->debugState() == want);
         }
     }},
    {"chatty_brain", [] {  // 返事をせずにログだけを出し続ける頭脳も、2 秒で止める
         if (captureCommand("python3 --version").empty()) return;
         TempDir t("chatty");
         write(t.path / "b.py", "import sys, time\nsys.stdin.readline()\nprint('{}', flush=True)\nsys.stdin.readline()\n"
                                "for i in range(16):\n    print('waiting...', flush=True)\n    time.sleep(0.5)\n");
         auto b = makePluginBrain((t.path / "b.py").string(), 0, false, World().defaultShape());
         CHECK(b != nullptr);
         if (!b) return;
         const auto start = std::chrono::steady_clock::now();
         b->update(SensorData());
         const double sec = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
         CHECK(sec > 1.5 && sec < 3.5);
     }},
    {"ball_stays_inside", [] {  // とても速い機体 2 台に押されても、ボールは壁の外へ出ない（設定ファイルで書ける速さの範囲）
         for (double speed : {3.0, 6.0})
             for (double accel : {20.0, 50.0}) {
                 World w(1);
                 w.p.out_of_bounds_rule = w.p.pushing_rule = w.p.multiple_defense_rule = false;
                 w.p.auto_lack_of_progress = w.p.goal_kickoff = false;
                 for (double y : {-0.1, 0.2}) {
                     Robot& r = w.addRobot(0, {0.1, y}, std::make_unique<FnController>([](const SensorData& s) {
                         return omniDrive(s, 90, 255 * 1.42, 0);  // 右（-y の壁）へ全力
                     }), "T");
                     r.max_wheel_speed = speed;
                     r.max_accel = accel;
                 }
                 w.ball.pos = {0.1, -0.5};
                 bool inside = true;
                 for (int i = 0; i < 2000; i++) {
                     w.step(0.001);
                     inside = inside && std::fabs(w.ball.pos.x) < w.field.total_len / 2 && std::fabs(w.ball.pos.y) < w.field.total_wid / 2;
                 }
                 CHECK(inside);
             }
     }},
#if !defined(_WIN32)
    {"dialog_quotes", [] {  // 場所や名前に引用符や $ があっても、選ぶ画面のコマンドにそのまま 1 つの値として届く
         const std::string dir = "/tmp/Ken's \"best\" $HOME `x`", name = "it's.team";
         // osascript と zenity の代わりに、届いた値を 1 行ずつ書き出すだけの関数を使う
         auto args = [](const std::string& cmd) {
             return "\n" + captureCommand("osascript() { for a in \"$@\"; do printf '%s\\n' \"$a\"; done; }; "
                                          "zenity() { osascript \"$@\"; }; " + cmd) + "\n";
         };
         auto has = [](const std::string& out, const std::string& line) { return out.find("\n" + line + "\n") != std::string::npos; };
         for (bool file : {false, true}) {
             CHECK(has(args(macOpenCommand("選ぶ", dir, file)), dir));
             CHECK(has(args(linuxOpenCommand("選ぶ", dir, file)), "--filename=" + dir + "/"));
         }
         const std::string save = args(macSaveCommand("保存", dir, name));
         CHECK(has(save, dir) && has(save, name));
         CHECK(has(args(linuxSaveCommand("保存", dir, name)), "--filename=" + dir + "/" + name));
     }},
#endif
    {"version_path_end", [] {  // 取り出した場所の最後に区切り（/ や \）を残さない（Windows では、引用符と並ぶとコマンドが壊れる）
         TempDir t("path_end");
         write(t.path / "repo" / "sim brain" / "a.txt", "1\n");
         commitAll(t.path / "repo");
         std::string log;
         const std::string dir = (t.path / "repo" / "sim brain").string();
         const std::string tree = extractGitVersion(dir, gitCommit(dir, "main"), (t.path / "out").string(), log, true);
         CHECK(!tree.empty() && tree.back() != '/' && tree.back() != '\\' && fs::exists(fs::path(tree) / "a.txt"));
     }},
#if defined(_WIN32)
    {"windows_quote", [] {  // 最後が \ の場所でも、閉じる引用符が文字として読まれない
         CHECK(shellQuote("C:\\a b\\") == "\"C:\\a b\\\\\"");
         CHECK(shellQuote("C:\\a b") == "\"C:\\a b\"");
     }},
    {"windows_utf8", [] {  // 日本語の場所を UTF-8 のまま使える（src/app/utf8.manifest）
         CHECK(GetACP() == CP_UTF8);
         TempDir t("日本語 フォルダ");
         write(t.path / "あ.txt", "x\n");
         std::string log;
         CHECK(fs::exists(t.path / "あ.txt") && runCommand("dir " + shellQuote((t.path / "あ.txt").string()), log));
     }},
    {"windows_kill_tree", [] {  // 入力が閉じても終わらないプログラムを、cmd の先の Python までまとめて止める
         if (captureCommand("python --version").empty()) return;
         TempDir t("kill");
         write(t.path / "b.py", "import os, sys, time\nsys.stdin.readline()\nprint('{\"name\": \"%d\"}' % os.getpid(), flush=True)\n"
                                "while True:\n    time.sleep(0.1)\n");
         DWORD pid = 0;
         {
             auto b = makePluginBrain((t.path / "b.py").string(), 0, false, World().defaultShape());
             CHECK(b != nullptr);
             if (b) pid = (DWORD)std::atoi(b->name());
         }
         CHECK(pid != 0);
         HANDLE h = OpenProcess(SYNCHRONIZE, FALSE, pid);
         CHECK(!h || WaitForSingleObject(h, 3000) == WAIT_OBJECT_0);
         if (h) CloseHandle(h);
     }},
#endif
    {"goal_from_behind", [] {  // ゴールの裏を転がったボールは得点にしない。正面から入れば得点になる
         for (double side : {-1.0, 1.0}) {
             World w(1);
             w.ball.pos = {side * 1.194, 0.620};
             w.ball.vel = {side * 0.13, -4.0};
             bool passed = false;  // 裏を通り抜けたか（通らなければ、確かめたことにならない）
             for (int i = 0; i < 1000; i++) {
                 w.step(0.001);
                 passed = passed || (std::fabs(w.ball.pos.x) > w.field.line_len / 2 + w.field.goal_d && std::fabs(w.ball.pos.y) < 0.2);
             }
             CHECK(passed && w.score[0] == 0 && w.score[1] == 0);
         }
         World w(1);
         w.ball.pos = {0.8, 0};
         w.ball.vel = {2, 0};
         for (int i = 0; i < 1000; i++) w.step(0.001);
         CHECK(w.score[0] == 1);
     }},
    {"headless_build_failure", [] {  // rcj_headless は、頭脳のビルドに失敗したら、前にビルドした頭脳ではなくお手本で動く
         TempDir t("headless");
         const fs::path dir = t.path / "brain";
         write(dir / "CMakeLists.txt", "cmake_minimum_required(VERSION 3.16)\nproject(b LANGUAGES CXX)\n"
                                       "include(${RCJ_SIM_DIR}/cmake/RcjBrain.cmake)\nrcj_add_brain(headless_old brain.cpp)\n");
         write(dir / "brain.cpp", "#include <rcj_brain.h>\nRCJ_EXPORT void rcj_setup(const RcjRobotInfo*) {}\n"
                                  "RCJ_EXPORT void rcj_loop(const RcjSensors*, RcjCommand*) {}\n"
                                  "RCJ_EXPORT const char* rcj_name() { return \"Old Brain\"; }\n");
         write(t.path / "my.team", "brain = brain\n");
         auto play = [&](const fs::path& brain) {
             std::string log;
             runCommand(shellQuote(RCJ_HEADLESS) + " 0.01 1 2 2 " + shellQuote(brain.string()) + " sample", log);
             return log;
         };
         CHECK(play(dir).find("A0 = Old Brain") != std::string::npos);
         std::this_thread::sleep_for(std::chrono::milliseconds(1100));
         write(dir / "brain.cpp", "#error broken\n");
         for (const fs::path& brain : {dir, t.path / "my.team"}) {
             const std::string out = play(brain);
             CHECK(out.find("build failed") != std::string::npos && out.find("Old Brain") == std::string::npos);
             CHECK(out.find("final score") != std::string::npos);
         }
         std::error_code ec;
         const std::string lib = brainLibrary(dir.string());
         if (!lib.empty()) fs::remove_all(fs::path(lib).parent_path().parent_path(), ec);
     }},
    {"python_utf8", [] {  // PC の文字の形が UTF-8 でなくても（日本語の Windows など）、日本語の名前の Python の頭脳が動く
         if (!hasPython()) return;
         TempDir t("utf8");
         fs::copy_file(fs::path(RCJ_EXAMPLES_DIR) / "brain_python" / "rcj_brain.py", t.path / "rcj_brain.py");
         write(t.path / "b.py", "import rcj_brain\nrcj_brain.run(lambda info: None, lambda s, out: None, name='表')\n");
         for (const char* enc : {"cp932", "cp1252"}) {
             setEnv("PYTHONIOENCODING", enc);
             auto b = makePluginBrain((t.path / "b.py").string(), 0, false, World().defaultShape());
             CHECK(b && std::string(b->name()) == "表");
         }
         setEnv("PYTHONIOENCODING", "");
     }},
    {"time_precision", [] {  // 長く動かしても、頭脳に届く時刻は 1 ms ずつ進む
         if (!hasPython()) return;
         TempDir t("time");
         write(t.path / "b.py", "import sys, json\nsys.stdin.readline()\nprint('{}', flush=True)\n"
                                "for l in sys.stdin:\n    print('{\"state\": %d}' % round(json.loads(l)['time_ms'] - 1000000), flush=True)\n");
         auto b = makePluginBrain((t.path / "b.py").string(), 0, false, World().defaultShape());
         CHECK(b != nullptr);
         if (!b) return;
         for (int ms : {1, 2, 3}) {
             SensorData s;
             s.time_ms = 1000000 + ms;
             b->update(s);
             CHECK(b->debugState() == ms);
         }
     }},
    {"run_other_folder", [] {  // 「run: コマンド」のチームは、コマンドが動かなくなる別のフォルダには書き出さず、理由を出す
         TempDir t("run_dir");
         write(t.path / "a" / "my.team", "name = Run\nbrain = run: node brain.js\n");
         fs::create_directories(t.path / "b");
         TeamBrain team;
         std::string err;
         CHECK(loadTeamFile((t.path / "a" / "my.team").string(), team, err));
         CHECK(!exportTeamFile((t.path / "b" / "copy.team").string(), team, err) && !err.empty());
         CHECK(!fs::exists(t.path / "b" / "copy.team"));
         CHECK(exportTeamFile((t.path / "a" / "copy.team").string(), team, err));  // 同じフォルダならよい
     }},
    {"save_over_other_team", [] {  // 別のチームのファイルを保存先に選んだら、前のチームの頭脳と名前を残さない
         TempDir t("save_as");
         const std::string other = (t.path / "other.team").string(), mine = (t.path / "mine.team").string();
         write(other, "name = Other\nbrain = other_brain.py\n");
         write(mine, "# memo\nname = Mine\nbrain = sample\n");
         TeamBrain team, back;
         team.name = "Mine";
         std::string err;
         CHECK(saveTeamAs(other, mine, team, err) && loadTeamFile(other, back, err));
         CHECK(back.name == "Mine" && back.kind == Brain::Sample);
         CHECK(saveTeamAs(mine, mine, team, err) && read(mine).find("# memo") != std::string::npos);  // いまのファイルなら、メモは残す
     }},
    {"team_extension", [] {  // 名前の終わりに .team が無ければ足す。足した名前のファイルがもうあれば、黙って上書きしない
         TempDir t("ext");
         std::string err;
         const std::string plain = (t.path / "myteam").string();
         CHECK(teamSavePath(plain, err) == plain + ".team");
         CHECK(teamSavePath(plain + ".team", err) == plain + ".team");
         CHECK(teamSavePath("", err).empty() && err.empty());  // 選ぶのをやめた
         write(plain + ".team", "name = X\n");
         CHECK(teamSavePath(plain, err).empty() && !err.empty());
         CHECK(teamSavePath(plain + ".team", err) == plain + ".team");  // 自分で選んだなら、上書きは画面が確かめている
     }},
    {"dialog_start", [] {  // 無い場所や「run: コマンド」から選び始めても、実際にあるフォルダを開く
         TempDir t("start");
         write(t.path / "in" / "b.py", "\n");
         const std::string in = (t.path / "in").string(), fallback = t.path.string();
         CHECK(existingFolder("run: node my_brain.js", fallback) == fallback);
         CHECK(existingFolder((t.path / "gone").string(), fallback) == fallback);
         CHECK(existingFolder("", fallback) == fallback);
         CHECK(existingFolder(in, fallback) == in);
         CHECK(existingFolder((t.path / "in" / "b.py").string(), fallback) == in);  // ファイルなら、それがあるフォルダ
     }},
    {"local_settings_keep", [] {  // 青を保存しても、まだ読み込めていない黄の選択は消えない
         TempDir t("local");
         const std::string ini = (t.path / "local.ini").string();
         write(ini, "# memo\r\nblue_team = /a/blue.team\r\nyellow_team = /b/日本 語.team\r\nui_scale = 1.25\r\n");
         LocalSettings s;
         s.read(ini);
         s.teamFile[0] = "/a/new.team";
         CHECK(s.write(ini));
         LocalSettings back;
         back.read(ini);
         CHECK(back.teamFile[0] == "/a/new.team" && back.teamFile[1] == "/b/日本 語.team" && back.uiScale == 1.25f);
     }},
    {"typing_ends", [] {  // 数字を打ち込んでいたスライダーが画面から消えたら、打ち込みも終わる（キー操作が戻る）
         CHECK(typingAfterFrame(113, false) == -1);
         CHECK(typingAfterFrame(113, true) == 113);
         CHECK(typingAfterFrame(-1, false) == -1);
     }},
#if !defined(_WIN32)
    {"run_shell_command", [] {  // 「run:」には、cd や && を使ったコマンドも書ける
         if (!hasPython()) return;
         TempDir t("run_shell");
         write(t.path / "sub" / "b.py", "import os, sys\nsys.stdin.readline()\nprint('{\"name\": \"%s\"}' % os.environ.get('WHO', 'none'), flush=True)\n"
                                        "sys.stdin.read()\n");
         for (const char* cmd : {"run: cd sub && WHO=me python3 b.py", "run: WHO=me python3 sub/b.py"}) {
             std::string err;
             auto b = makePluginBrain(cmd, 0, false, World().defaultShape(), &err, t.path.string());
             CHECK(b && std::string(b->name()) == "me");
         }
     }},
    {"run_kill_tree", [] {  // 入力が閉じても終わらないプログラムを、sh の先の Python までまとめて止める
         if (!hasPython()) return;
         TempDir t("run_kill");
         write(t.path / "start.sh", "python3 b.py\necho end\n");
         write(t.path / "b.py", "import os, sys, time\nsys.stdin.readline()\nprint('{\"name\": \"%d\"}' % os.getpid(), flush=True)\n"
                                "end = time.time() + 15\nwhile time.time() < end:\n    time.sleep(0.1)\n");
         int pid = 0;
         {
             auto b = makePluginBrain("run: sh start.sh", 0, false, World().defaultShape(), nullptr, t.path.string());
             CHECK(b != nullptr);
             if (b) pid = std::atoi(b->name());
         }
         CHECK(pid > 0);
         bool gone = false;
         for (int i = 0; i < 30 && pid > 0 && !gone; i++) {
             gone = kill(pid, 0) != 0;
             std::this_thread::sleep_for(std::chrono::milliseconds(50));
         }
         CHECK(gone);
     }},
#endif
    {"air_versions", [] {  // 配る版の AIR は、入っている版を新しい順に選べる。無い版を選んだら、いちばん新しい版で動く
         TempDir t("air_versions");
#if defined(_WIN32)
         const char* os = "windows-x64";
#elif defined(__APPLE__)
         const char* os = "macos";
#else
         const char* os = "linux-x64";
#endif
         const std::string dir = t.path.string(), suffix = sharedLibSuffix();
         CHECK(listAirOpponents(AirRole::Attack, dir).empty() && airOpponentPath(AirRole::Attack, "", dir).empty());
         write(t.path / "2026-07" / os / ("air_attack" + suffix), "a");
         write(t.path / "2026-07" / os / ("air_defence" + suffix), "d");
         write(t.path / "2026-12" / os / ("air_attack" + suffix), "b");
         write(t.path / "2027-01" / "other-os" / ("air_attack" + suffix), "c");  // この OS では使えない
         write(t.path / "memo" / os / ("air_attack" + suffix), "x");             // 版の名前ではない
         const auto a = listAirOpponents(AirRole::Attack, dir), d = listAirOpponents(AirRole::Defence, dir);
         CHECK(a.size() == 2 && a[0].ref == "2026-12" && a[0].label == "12月(引退後)" && a[1].ref == "2026-07" && a[1].label == "7月(世界大会)");
         CHECK(airOpponentLabel("2027-01") == "2027 年 1 月の版");  // 名前を決めていない版は、年と月で出す
         CHECK(d.size() == 1 && d[0].ref == "2026-07");
         auto version = [&](AirRole role, const std::string& v) {
             return fs::path(airOpponentPath(role, v, dir)).parent_path().parent_path().filename().string();
         };
         CHECK(version(AirRole::Attack, "") == "2026-12" && version(AirRole::Attack, "2026-07") == "2026-07");
         CHECK(version(AirRole::Attack, "2025-01") == "2026-12" && version(AirRole::Defence, "2026-12") == "2026-07");
         CHECK(isAirOpponentVersion("2026-12") && !isAirOpponentVersion("9addf6b") && !isAirOpponentVersion("2026-1") && !isAirOpponentVersion(""));
     }},
    {"air_opponent_team", [] {  // 配る版の AIR は、一緒に入れた air.team の形と速さで動く。air.team が無くても動く
         TempDir t("air_team");
         write(t.path / "air.team", "brain = air\n[attacker]\nmax_speed_mps = 2\nbrake_mps2 = 8\n[defender]\nmax_speed_mps = 1.15\npocket_width_cm = 4\n");
         const TeamBrain a = airOpponentTeam("2026-07", t.path.string());
         CHECK(a.kind == Brain::Air && a.commit[0] == "2026-07" && a.commit[1] == "2026-07");
         CHECK(a.robot[0].max_wheel_speed == 2 && a.robot[0].max_brake == 8 && a.robot[1].max_wheel_speed == 1.15 && a.robot[1].custom_shape);
         const TeamBrain none = airOpponentTeam("", (t.path / "no").string());
         CHECK(none.kind == Brain::Air && none.commit[0].empty() && none.robot[0].max_wheel_speed == 0);
     }},
    {"air_version_in_team_file", [] {  // 設定ファイルに「air@版」と書ける。書き出しても版が残る（開発用の git の版は書かない）
         TempDir t("air_at");
         TeamBrain a;
         std::string err;
         write(t.path / "a.team", "brain = air@2026-07\n");
         CHECK(loadTeamFile((t.path / "a.team").string(), a, err) && a.kind == Brain::Air && a.commit[0] == "2026-07" && a.commit[1] == "2026-07");
         a = TeamBrain(Brain::Air);
         a.commit[0] = "2026-07";  // 攻撃機だけ版を選んだ
         TeamBrain back;
         CHECK(exportTeamFile((t.path / "b.team").string(), a, err) && loadTeamFile((t.path / "b.team").string(), back, err));
         CHECK(back.kind == Brain::Air && back.commit[0] == "2026-07" && back.commit[1].empty());
         a.commit[0] = "9addf6b0000000000000000000000000000000aa";
         CHECK(exportTeamFile((t.path / "c.team").string(), a, err) && loadTeamFile((t.path / "c.team").string(), back, err) && back.commit[0].empty());
         write(t.path / "d.team", "brain = air@abc\n");
         CHECK(!loadTeamFile((t.path / "d.team").string(), back, err) && err.find("air@") != std::string::npos);
     }},
    {"air_setup", [] {  // AIR を選ぶと AIR の形と速さになり、ほかの頭脳に変えると、選ぶ前の値に戻る
         struct Fake {
             RobotSetup robot[2][2];
             double robotSpeed[4], robotAccel[4], robotKick[4];
             AirSetup airSetup[2];
         } ui;
         RobotSetup mine[2];
         mine[0].max_wheel_speed = 1.2;
         for (int t = 0; t < 2; t++) setRobots(ui, t, mine);
         TeamBrain air(Brain::Air);
         air.robot[0].max_wheel_speed = 2.0;
         air.robot[1].max_wheel_speed = 1.15;
         air.robot[0].cam_delay = 0.03;
         enterAir(ui, 1, air);
         enterAir(ui, 1, air);  // 2 回選んでも、元の値を忘れない
         CHECK(ui.robotSpeed[2] == 2.0 && ui.robotSpeed[3] == 1.15 && ui.robot[1][0].cam_delay == 0.03);
         CHECK(ui.robotSpeed[0] == 1.2);  // 相手のチームは変えない
         leaveAir(ui, 1);
         CHECK(ui.robotSpeed[2] == 1.2 && ui.robotSpeed[3] == Params().max_wheel_speed && ui.robot[1][0].cam_delay == 0);
         ui.robotSpeed[2] = 0.7;
         leaveAir(ui, 1);  // AIR を選んでいなければ何もしない
         CHECK(ui.robotSpeed[2] == 0.7);
     }},
    // NEXT
};

int main(int argc, char** argv) {
    std::setvbuf(stdout, nullptr, _IONBF, 0);
    int ran = 0;
    for (const auto& [name, body] : kTests) {
        if (argc > 1 && name != argv[1]) continue;
        std::printf("%s\n", name.c_str());
        body();
        ran++;
    }
    if (ran == 0) {
        std::printf("no such test\n");
        return 1;
    }
    if (failures == 0) std::printf("all robust tests passed\n");
    return failures ? 1 : 0;
}
