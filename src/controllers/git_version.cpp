#include "git_version.h"

#include <algorithm>
#include <filesystem>
#include <fstream>

#include "process.h"

#ifndef RCJ_GIT
#define RCJ_GIT "git"
#endif

namespace rcj {
namespace {

namespace fs = std::filesystem;

// dir の git で、args を動かした出力
std::string git(const std::string& dir, const std::string& args) {
    return captureCommand(shellQuote(RCJ_GIT) + " -C " + shellQuote(dir) + " " + args);
}

// 1 行ずつに分ける
std::vector<std::string> lines(const std::string& text) {
    std::vector<std::string> out;
    size_t pos = 0;
    while (pos < text.size()) {
        size_t end = text.find('\n', pos);
        if (end == std::string::npos) end = text.size();
        if (end > pos) out.push_back(text.substr(pos, end - pos));
        pos = end + 1;
    }
    return out;
}

}  // namespace

std::vector<GitVersion> listGitVersions(const std::string& dir, int maxCommits) {
    std::vector<GitVersion> out;
    std::error_code ec;
    if (dir.empty() || !fs::is_directory(dir, ec) || git(dir, "rev-parse --is-inside-work-tree") != "true") return out;
    // ブランチ。手元のものと、GitHub など（origin/…）のもの。同じ名前なら手元のほうだけ出す
    std::vector<std::string> local = lines(git(dir, "for-each-ref --format=" + shellQuote("%(refname:short)") + " refs/heads"));
    for (const std::string& b : local) out.push_back({b, b, true});
    for (const std::string& b : lines(git(dir, "for-each-ref --format=" + shellQuote("%(refname:short)") + " refs/remotes"))) {
        size_t slash = b.find('/');
        if (slash == std::string::npos || b.substr(slash + 1) == "HEAD") continue;
        if (std::find(local.begin(), local.end(), b.substr(slash + 1)) != local.end()) continue;
        out.push_back({b, b, true});
    }
    // 新しい順のコミット（全部のブランチから）: 「番号 日付 説明」
    for (const std::string& line : lines(git(dir, "log --all --date=short --format=" + shellQuote("%H%x09%h %ad %s") + " -n " +
                                                      std::to_string(maxCommits)))) {
        size_t tab = line.find('\t');
        if (tab != std::string::npos) out.push_back({line.substr(0, tab), line.substr(tab + 1), false});
    }
    return out;
}

std::string gitCommit(const std::string& dir, const std::string& ref) {
    std::string commit = git(dir, "rev-parse --verify " + shellQuote(ref + "^{commit}"));
    return commit.size() == 40 ? commit : "";
}

std::string extractGitVersion(const std::string& dir, const std::string& commit, const std::string& root, std::string& log,
                              bool whole) {
    // dir が git の中のどこにあるか（reference/ のように、リポジトリの一部のこともある）
    std::string top = git(dir, "rev-parse --show-toplevel");
    std::string prefix = git(dir, "rev-parse --show-prefix");
    if (top.empty()) {
        log += "not a git repository: " + dir + "\n";
        return "";
    }
    fs::path src = fs::path(root) / "src";
    while (!prefix.empty() && prefix.back() == '/') prefix.pop_back();  // 「sim/」の / を取る（場所の最後に区切りが残らないように）
    fs::path tree = (src / prefix).lexically_normal();
    fs::path done = fs::path(root) / (whole ? ".extracted_all" : ".extracted");  // 取り出し終わった印
    std::error_code ec;
    if (fs::exists(done, ec)) return tree.string();
    fs::remove_all(src, ec);
    fs::create_directories(src, ec);
    std::string pathspec = whole || prefix.empty() ? "" : " -- " + shellQuote(prefix);
    // いったんファイルに出し、git と tar の結果をそれぞれ確かめる（「git | tar」では git の失敗に気づけない）
    const fs::path tar = fs::path(root) / "src.tar";
    bool ok = runCommand(shellQuote(RCJ_GIT) + " -C " + shellQuote(top) + " archive --format=tar -o " +
                         shellQuote(fs::absolute(tar).string()) + " " + commit + pathspec, log);
    // 場所を tar に渡さず < で読ませる（「C:」で始まる場所を、別の PC の名前だと思う tar があるため）
    // 区切りは / にする（Git Bash などの GNU tar は、-C の場所の \b や \0 を特別な文字として読む）
    ok = ok && runCommand("tar -x -C " + shellQuote(src.generic_string()) + " < " + shellQuote(tar.string()), log);
    fs::remove(tar, ec);
    if (!ok || !fs::is_directory(tree, ec)) {
        log += "could not extract " + commit.substr(0, 12) + " of " + dir + "\n";
        return "";
    }
    std::ofstream(done) << commit << "\n";
    return tree.string();
}

}  // namespace rcj
