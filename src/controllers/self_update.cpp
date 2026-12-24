#include "controllers/self_update.h"

#include <cstdlib>
#include <filesystem>
#include <fstream>

#include "controllers/process.h"

#if defined(_WIN32)
#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#include <windows.h>
#else
#include <unistd.h>
#endif

#ifndef RCJ_GIT
#define RCJ_GIT "git"
#endif

namespace fs = std::filesystem;

namespace rcj {

namespace {

std::string git(const std::string& repo) { return shellQuote(RCJ_GIT) + " -C " + shellQuote(repo) + " "; }

// 合言葉を聞かれても答えられない（画面からは打てない）ので、聞かずに失敗させる
void noPasswordPrompt() {
#if defined(_WIN32)
    _putenv_s("GIT_TERMINAL_PROMPT", "0");
#else
    setenv("GIT_TERMINAL_PROMPT", "0", 1);
#endif
}

// 「取り込んだが、まだ作り直せていない」の印。git のフォルダの中に置くので、変更としては数えられない。
// 自分で cmake --build したときは、CMakeLists.txt の rcj_sim のところが消す
fs::path pendingMark(const std::string& repo) {
    const std::string dir = captureCommand(git(repo) + "rev-parse --absolute-git-dir");
    return dir.empty() ? fs::path() : fs::path(dir) / "rcj_update_pending";
}

#if defined(_WIN32)
// 動いている exe の場所（更新で名前を変える前に覚えておく）
std::string exePath() {
    static std::string path = [] {
        char buf[MAX_PATH * 4];
        DWORD n = GetModuleFileNameA(nullptr, buf, sizeof buf);
        return std::string(buf, n);
    }();
    return path;
}
std::string oldExePath() { return exePath() + ".old"; }
#endif

}  // namespace

UpdateCheck checkForUpdate(const std::string& repo) {
    noPasswordPrompt();
    UpdateCheck c;
    if (captureCommand(git(repo) + "rev-parse --show-toplevel").empty()) {
        c.error = "git で管理されていない（git clone で入れたときだけ更新できる）";
        return c;
    }
    std::error_code ec;
    c.needsBuild = fs::exists(pendingMark(repo), ec);
    if (captureCommand(git(repo) + "rev-parse --abbrev-ref @{u}").empty()) {
        c.error = "取ってきた元（GitHub）が分からない";
        return c;
    }
    std::string log;
    if (!runCommand(git(repo) + "fetch --quiet", log)) {
        c.error = "GitHub につながらない";
        return c;
    }
    const std::string n = captureCommand(git(repo) + "rev-list --count HEAD..@{u}");
    if (n.empty()) {
        c.error = "新しい版の数を数えられない";
        return c;
    }
    c.ok = true;
    c.behind = std::atoi(n.c_str());
    return c;
}

bool pullUpdate(const std::string& repo, std::string& log) {
    noPasswordPrompt();
    if (!captureCommand(git(repo) + "status --porcelain --untracked-files=no").empty()) {
        log += "保存していない変更があるので、更新しませんでした（git stash などで片付けてから）\n";
        return false;
    }
    // 先に印を付ける（取り込んだ直後に止まっても、作り直しが必要だと分かるように）
    const fs::path mark = pendingMark(repo);
    std::error_code ec;
    const bool marked = fs::exists(mark, ec);
    std::ofstream(mark) << "\n";
    if (!runCommand(git(repo) + "pull --ff-only --quiet", log)) {
        if (!marked) fs::remove(mark, ec);
        log += "手元にしかないコミットがあるなどで、新しい版に並べられませんでした（何も変えていません）\n";
        return false;
    }
    return true;
}

void updateBuilt(const std::string& repo) {
    std::error_code ec;
    fs::remove(pendingMark(repo), ec);
}

bool buildSimulator(std::string& log) {
#if defined(_WIN32)
    // 動いている exe は上書きできないが、名前は変えられる。作り直しに失敗したら元に戻す
    std::error_code ec;
    fs::remove(oldExePath(), ec);
    fs::rename(exePath(), oldExePath(), ec);
    const bool renamed = !ec;
    bool ok = cmakeBuild(RCJ_SOURCE_DIR, RCJ_BUILD_DIR, "", log, "rcj_sim");
    if (!ok && renamed && !fs::exists(exePath())) fs::rename(oldExePath(), exePath(), ec);
#else
    const bool ok = cmakeBuild(RCJ_SOURCE_DIR, RCJ_BUILD_DIR, "", log, "rcj_sim");
#endif
    if (ok) updateBuilt(RCJ_SOURCE_DIR);
    return ok;
}

void restartSimulator(int argc, char** argv) {
#if defined(_WIN32)
    std::string cmd = "\"" + exePath() + "\"";
    for (int i = 1; i < argc; i++) cmd += std::string(" \"") + argv[i] + "\"";
    STARTUPINFOA si{};
    si.cb = sizeof si;
    PROCESS_INFORMATION pi{};
    if (CreateProcessA(nullptr, cmd.data(), nullptr, nullptr, FALSE, 0, nullptr, nullptr, &si, &pi)) {
        CloseHandle(pi.hThread);
        CloseHandle(pi.hProcess);
    }
#else
    (void)argc;
    execv(argv[0], argv);  // うまくいけば、ここから先には戻らない
#endif
}

void removeOldExecutable() {
#if defined(_WIN32)
    std::error_code ec;
    fs::remove(oldExePath(), ec);
#endif
}

bool isBundledExample(const std::string& path, const std::string& repo) {
    if (path.empty()) return false;
    std::error_code ec;
    const fs::path file = fs::weakly_canonical(path, ec), root = fs::weakly_canonical(repo, ec);
    const std::string rel = file.lexically_relative(root).generic_string();
    if (rel.rfind("examples/", 0) != 0) return false;
    return !captureCommand(git(repo) + "ls-files -- " + shellQuote(rel)).empty();
}

std::string simulatorRepo() { return RCJ_SOURCE_DIR; }

}  // namespace rcj
