// git で管理しているフォルダの、ブランチやコミットごとの版を選んで取り出す。
// AIR の実機プログラム（air_firmware）と、差し込んだ頭脳（plugin_brain）の両方が使う。
// 取り出すのは build/ の下で、元のフォルダの中身や、いま選んでいるブランチは変えない
#pragma once
#include <string>
#include <vector>

namespace rcj {

struct GitVersion {
    std::string ref;    // git に渡す名前（ブランチ名かコミット番号）
    std::string label;  // 画面に出す名前
    bool branch = false;
};

// dir が入っている git の、選べる版の一覧（ブランチ、続いて新しい順のコミット）。git で管理されていなければ空
std::vector<GitVersion> listGitVersions(const std::string& dir, int maxCommits = 40);

// ref の版のコミット番号（40 文字）。見つからなければ空
std::string gitCommit(const std::string& dir, const std::string& ref);

// dir の中身を commit の版で root/src/ の下へ取り出し、取り出した dir の場所を返す（失敗したら空。log に理由）。
// root/src/ には、リポジトリの中での dir の場所のままで入る。取り出し済みなら何もしない。
// whole が true なら、dir の外（隣のフォルダなど）も含めてリポジトリ全体を取り出す
std::string extractGitVersion(const std::string& dir, const std::string& commit, const std::string& root, std::string& log,
                              bool whole = false);

}  // namespace rcj
