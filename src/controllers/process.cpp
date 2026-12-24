#include "process.h"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdio>
#include <filesystem>
#include <thread>

#if defined(_WIN32)
#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#include <process.h>
#include <windows.h>
#define popen _popen
#define pclose _pclose
#else
#include <dlfcn.h>
#include <fcntl.h>
#include <poll.h>
#include <signal.h>
#include <spawn.h>
#include <sys/wait.h>
#include <unistd.h>
extern char** environ;
#endif

#ifndef RCJ_FW_SUFFIX
#define RCJ_FW_PREFIX "lib"
#define RCJ_FW_SUFFIX ".dylib"
#endif
#ifndef RCJ_CMAKE
#define RCJ_CMAKE "cmake"
#endif

namespace rcj {

namespace fs = std::filesystem;

const char* sharedLibPrefix() { return RCJ_FW_PREFIX; }
const char* sharedLibSuffix() { return RCJ_FW_SUFFIX; }

std::string shellQuote(const std::string& s) {
#if defined(_WIN32)
    // Windows のファイル名には " を使えない。最後の \ は、閉じる " と並ぶと文字の「"」として読まれるので二重にする
    size_t end = s.find_last_not_of('\\');
    size_t tail = s.size() - (end == std::string::npos ? 0 : end + 1);
    return "\"" + s + std::string(tail, '\\') + "\"";
#else
    std::string q = "'";
    for (char c : s) q += c == '\'' ? std::string("'\\''") : std::string(1, c);
    return q + "'";
#endif
}

#if defined(_WIN32)
static const char* kNullDev = "NUL";
#else
static const char* kNullDev = "/dev/null";
#endif

// popen に渡す形。Windows の cmd は、命令が " で始まると最初と最後の " を外してしまうので、全体をもう一組の " で包む
static std::string shellLine(const std::string& cmd) {
#if defined(_WIN32)
    return "\"" + cmd + "\"";
#else
    return cmd;
#endif
}

std::string captureCommand(const std::string& cmd) {
    std::string out;
    FILE* p = popen(shellLine(cmd + " 2>" + kNullDev).c_str(), "r");
    if (!p) return out;
    char buf[1024];
    while (std::fgets(buf, sizeof buf, p)) out += buf;
    if (pclose(p) != 0) return "";
    while (!out.empty() && (out.back() == '\n' || out.back() == '\r')) out.pop_back();
    return out;
}

bool runCommand(const std::string& cmd, std::string& log) {
    FILE* p = popen(shellLine(cmd + " 2>&1").c_str(), "r");
    if (!p) {
        log += "could not start: " + cmd + "\n";
        return false;
    }
    char buf[512];
    while (std::fgets(buf, sizeof buf, p)) log += buf;
    return pclose(p) == 0;
}

bool cmakeBuild(const std::string& sourceDir, const std::string& buildDir, const std::string& extraArgs, std::string& log,
                const std::string& targets) {
    std::error_code ec;
    const std::string cmake = shellQuote(RCJ_CMAKE);
    if (!fs::exists(fs::path(buildDir) / "CMakeCache.txt", ec)) {
        std::string cfg = cmake + " -S " + shellQuote(sourceDir) + " -B " + shellQuote(buildDir) + " -DCMAKE_BUILD_TYPE=Release " + extraArgs;
        if (!runCommand(cfg, log)) {
            fs::remove_all(buildDir, ec);  // 設定に失敗したら、次は最初からやり直す
            return false;
        }
    }
    // --config は Visual Studio のように 1 つのフォルダに Debug / Release を作る道具のため（ほかでは無視される）
    std::string cmd = cmake + " --build " + shellQuote(buildDir) + " --config Release --parallel";
    if (!targets.empty()) cmd += " --target " + targets;
    return runCommand(cmd, log);
}

PrivateLib::~PrivateLib() {
    if (handle_) {
#if defined(_WIN32)
        FreeLibrary((HMODULE)handle_);
#else
        dlclose(handle_);
#endif
    }
    std::error_code ec;
    if (!copy_.empty()) fs::remove(copy_, ec);
}

bool PrivateLib::open(const std::string& lib, const std::string& copyDir, std::string& err) {
    static std::atomic<int> serial{0};  // 連続対戦では、いくつもの試合を同時に作る
#if defined(_WIN32)
    long pid = (long)_getpid();
#else
    long pid = (long)getpid();
#endif
    std::error_code ec;
    fs::create_directories(copyDir, ec);
    fs::path copy = fs::path(copyDir) / ("lib_" + std::to_string(pid) + "_" + std::to_string(serial++) + RCJ_FW_SUFFIX);
    fs::copy_file(lib, copy, fs::copy_options::overwrite_existing, ec);
    if (ec) {
        err = "could not copy " + lib + ": " + ec.message();
        return false;
    }
    copy_ = copy.string();
#if defined(_WIN32)
    handle_ = (void*)LoadLibraryA(copy_.c_str());
    if (!handle_) err = "LoadLibrary failed (" + std::to_string((unsigned long)GetLastError()) + "): " + lib;
#else
    handle_ = dlopen(copy_.c_str(), RTLD_NOW | RTLD_LOCAL);
    if (!handle_) err = dlerror();
#endif
    return handle_ != nullptr;
}

void* PrivateLib::symbol(const char* name) const {
    if (!handle_) return nullptr;
#if defined(_WIN32)
    return (void*)GetProcAddress((HMODULE)handle_, name);
#else
    return dlsym(handle_, name);
#endif
}

// ---- 子プロセス ----

#if defined(_WIN32)

bool ChildProcess::start(const std::string& command, const std::string& workDir, std::string& err) {
    SECURITY_ATTRIBUTES sa{sizeof(sa), nullptr, TRUE};  // 子に受け継がせる
    HANDLE inR, inW, outR, outW;
    if (!CreatePipe(&inR, &inW, &sa, 0) || !CreatePipe(&outR, &outW, &sa, 0)) {
        err = "CreatePipe failed";
        return false;
    }
    SetHandleInformation(inW, HANDLE_FLAG_INHERIT, 0);  // 親の側の口は受け継がせない
    SetHandleInformation(outR, HANDLE_FLAG_INHERIT, 0);
    STARTUPINFOA si{};
    si.cb = sizeof(si);
    si.dwFlags = STARTF_USESTDHANDLES;
    si.hStdInput = inR;
    si.hStdOutput = outW;
    si.hStdError = GetStdHandle(STD_ERROR_HANDLE);
    PROCESS_INFORMATION pi{};
    // /S と全体の " : cmd が命令の中の " を勝手に外さないように（popen と同じ問題）
    std::string cmd = "cmd.exe /S /C \"" + command + "\"";
    BOOL ok = CreateProcessA(nullptr, &cmd[0], nullptr, nullptr, TRUE, CREATE_NO_WINDOW | CREATE_SUSPENDED, nullptr,
                             workDir.empty() ? nullptr : workDir.c_str(), &si, &pi);
    CloseHandle(inR);
    CloseHandle(outW);
    if (!ok) {
        CloseHandle(inW);
        CloseHandle(outR);
        err = "could not start (" + std::to_string((unsigned long)GetLastError()) + "): " + command;
        return false;
    }
    // cmd の先で動く Python なども、まとめて止められる組（ジョブ）に入れてから動かし始める。
    // 組の口を閉じると、中のプログラムは全部止まる（シミュレーターが急に終わったときも残らない）
    job_ = CreateJobObjectA(nullptr, nullptr);
    if (job_) {
        JOBOBJECT_EXTENDED_LIMIT_INFORMATION info{};
        info.BasicLimitInformation.LimitFlags = JOB_OBJECT_LIMIT_KILL_ON_JOB_CLOSE;
        SetInformationJobObject((HANDLE)job_, JobObjectExtendedLimitInformation, &info, sizeof info);
        AssignProcessToJobObject((HANDLE)job_, pi.hProcess);
    }
    ResumeThread(pi.hThread);
    CloseHandle(pi.hThread);
    process_ = pi.hProcess;
    in_ = inW;
    out_ = outR;
    return true;
}

bool ChildProcess::writeLine(const std::string& line) {
    if (!in_) return false;
    std::string s = line + "\n";
    DWORD done = 0;
    return WriteFile((HANDLE)in_, s.data(), (DWORD)s.size(), &done, nullptr) && done == s.size();
}

bool ChildProcess::readLine(std::string& line, int timeoutMs) {
    auto until = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeoutMs);
    for (;;) {
        size_t nl = buf_.find('\n');
        if (nl != std::string::npos) {
            line = buf_.substr(0, nl);
            if (!line.empty() && line.back() == '\r') line.pop_back();
            buf_.erase(0, nl + 1);
            return true;
        }
        if (!out_) return false;
        DWORD avail = 0;
        if (!PeekNamedPipe((HANDLE)out_, nullptr, 0, nullptr, &avail, nullptr)) return false;  // 子が終わった
        if (avail > 0) {
            char tmp[4096];
            DWORD got = 0;
            if (!ReadFile((HANDLE)out_, tmp, std::min<DWORD>(avail, sizeof tmp), &got, nullptr) || got == 0) return false;
            buf_.append(tmp, got);
            continue;
        }
        if (std::chrono::steady_clock::now() > until) return false;
        std::this_thread::yield();
    }
}

void ChildProcess::stop() {
    if (in_) CloseHandle((HANDLE)in_);
    in_ = nullptr;
    if (process_) {
        if (WaitForSingleObject((HANDLE)process_, 300) != WAIT_OBJECT_0) TerminateProcess((HANDLE)process_, 1);
        CloseHandle((HANDLE)process_);
        process_ = nullptr;
    }
    if (job_) CloseHandle((HANDLE)job_);  // まだ残っている子や孫も、ここで止まる
    job_ = nullptr;
    if (out_) CloseHandle((HANDLE)out_);
    out_ = nullptr;
}

#else

bool ChildProcess::start(const std::string& command, const std::string& workDir, std::string& err) {
    signal(SIGPIPE, SIG_IGN);  // 子が先に終わっても、書き込んだときにシミュレーターごと止まらないように
    int in[2], out[2];
    if (pipe(in) != 0 || pipe(out) != 0) {
        err = "pipe failed";
        return false;
    }
    // 親の側の口は、ほかの子に受け継がれないようにする
    fcntl(in[1], F_SETFD, FD_CLOEXEC);
    fcntl(out[0], F_SETFD, FD_CLOEXEC);
    posix_spawn_file_actions_t fa;
    posix_spawn_file_actions_init(&fa);
    posix_spawn_file_actions_adddup2(&fa, in[0], 0);
    posix_spawn_file_actions_adddup2(&fa, out[1], 1);
    posix_spawn_file_actions_addclose(&fa, in[0]);
    posix_spawn_file_actions_addclose(&fa, out[1]);
    // command には cd や && も書けるので、行を分けてそのまま渡す
    std::string script = workDir.empty() ? command : "cd " + shellQuote(workDir) + " || exit 1\n" + command;
    const char* argv[] = {"/bin/sh", "-c", script.c_str(), nullptr};
    pid_t pid;
    // sh の先で動く Python なども、まとめて止められるように、新しい組（プロセスグループ）にする
    posix_spawnattr_t attr;
    posix_spawnattr_init(&attr);
    posix_spawnattr_setflags(&attr, POSIX_SPAWN_SETPGROUP);
    posix_spawnattr_setpgroup(&attr, 0);
    int rc = posix_spawn(&pid, "/bin/sh", &fa, &attr, (char* const*)argv, environ);
    posix_spawnattr_destroy(&attr);
    posix_spawn_file_actions_destroy(&fa);
    close(in[0]);
    close(out[1]);
    if (rc != 0) {
        close(in[1]);
        close(out[0]);
        err = "could not start: " + command;
        return false;
    }
    pid_ = pid;
    in_ = in[1];
    out_ = out[0];
    return true;
}

bool ChildProcess::writeLine(const std::string& line) {
    if (in_ < 0) return false;
    std::string s = line + "\n";
    size_t done = 0;
    while (done < s.size()) {
        ssize_t n = write(in_, s.data() + done, s.size() - done);
        if (n <= 0) return false;
        done += (size_t)n;
    }
    return true;
}

bool ChildProcess::readLine(std::string& line, int timeoutMs) {
    auto until = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeoutMs);
    for (;;) {
        size_t nl = buf_.find('\n');
        if (nl != std::string::npos) {
            line = buf_.substr(0, nl);
            if (!line.empty() && line.back() == '\r') line.pop_back();
            buf_.erase(0, nl + 1);
            return true;
        }
        if (out_ < 0) return false;
        int left = (int)std::chrono::duration_cast<std::chrono::milliseconds>(until - std::chrono::steady_clock::now()).count();
        if (left < 0) return false;
        pollfd pf{out_, POLLIN, 0};
        if (poll(&pf, 1, left) <= 0) return false;
        char tmp[4096];
        ssize_t n = read(out_, tmp, sizeof tmp);
        if (n <= 0) return false;  // 子が終わった
        buf_.append(tmp, (size_t)n);
    }
}

void ChildProcess::stop() {
    if (in_ >= 0) close(in_);  // 子から見ると入力が終わる（行儀のよい頭脳はここで終わる）
    in_ = -1;
    if (pid_ > 0) {
        // 終わるのを少し待つ。片付け（waitpid）は組を止めたあとにする（先に片付けると、番号がほかのプログラムに使われうる）
        for (int i = 0; i < 30; i++) {
            siginfo_t info{};
            if (waitid(P_PID, (id_t)pid_, &info, WEXITED | WNOHANG | WNOWAIT) != 0 || info.si_pid == pid_) break;
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
        kill(-pid_, SIGKILL);  // まだ残っている子や孫も、組ごと止める
        int status;
        waitpid(pid_, &status, 0);
        pid_ = -1;
    }
    if (out_ >= 0) close(out_);
    out_ = -1;
}

#endif

ChildProcess::~ChildProcess() { stop(); }

}  // namespace rcj
