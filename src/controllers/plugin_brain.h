// ほかのチームが作った頭脳を差し込んで使う。頭脳との約束は include/rcj_brain.h に書いてある。
// 差し込めるもの:
//   - 共有ライブラリのファイル（.dylib / .so / .dll）
//   - CMakeLists.txt のあるフォルダ。シミュレーターが build/brains/ の下でビルドしてから読み込む
//     （CMakeLists.txt の書き方は examples/brain/ を参照）
//   - 別のプログラムとして動く頭脳。.py のファイル（Python で動かす）か、「run: コマンド」。
//     標準入出力で 1 行ずつ JSON をやり取りする（docs/brain-process.md、お手本は examples/brain_python/）
#pragma once
#include <memory>
#include <string>

#include <vector>

#include "git_version.h"
#include "sim/controller.h"
#include "sim/world.h"

namespace rcj {

// path がフォルダ（CMakeLists.txt がある）なら true
bool isBrainProject(const std::string& path);

// フォルダの頭脳をビルドする（2 回目からは変わったところだけ）。終わるまで戻らない。成功したら true
bool buildBrainProject(const std::string& dir, std::string& log);

// 読み込む共有ライブラリのファイル。フォルダなら、ビルドしてできたもの（まだ無ければ空）
std::string brainLibrary(const std::string& path);

// 差し込んだ頭脳を 1 台ぶん作る。team はゴールの色を決めるのに使う（チーム 0 は自ゴールが青）、
// defender はディフェンスとして置くか、shape はそのロボットの形。
// workDir は「run: コマンド」を動かすフォルダ（チームの設定ファイルのフォルダ。空ならいまのフォルダ）。
// 読み込めなければ nullptr（err に理由）
std::unique_ptr<Controller> makePluginBrain(const std::string& path, int team, bool defender, const RobotShape& shape,
                                            std::string* err = nullptr, const std::string& workDir = "");

// ---- ブランチやコミットごとの版 ----
// 頭脳のフォルダ（ファイルなら、それがあるフォルダ）が git で管理されていれば、その中の好きな版を選べる。
// 選んだ版は build/brain_versions/ の下へ取り出すので、元のフォルダの中身や、いま選んでいるブランチは変えない

// 選べる版の一覧（ブランチ、続いて新しい順のコミット）。git で管理されていない・「run: コマンド」なら空
std::vector<GitVersion> listBrainVersions(const std::string& path, int maxCommits = 40);

// ref の版を取り出し、フォルダならビルドもする（2 回目からは変わったところだけ）。終わるまで戻らない。
// 成功したら commit にその版のコミット番号（40 文字。ブランチなら、いまの先頭のコミット）、
// versionPath に取り出した頭脳の場所（makePluginBrain() にそのまま渡せる）を入れる
bool buildBrainVersion(const std::string& path, const std::string& ref, std::string& commit, std::string& versionPath,
                       std::string& log);

// 別のプログラムとして動く頭脳か（.py か「run: コマンド」）
bool isProcessBrain(const std::string& path);
// 別のプログラムとして動く頭脳を起動する（process_brain.cpp）
std::unique_ptr<Controller> makeProcessBrain(const std::string& spec, const std::string& workDir, int team, bool defender,
                                             const RobotShape& shape, std::string& err);

}  // namespace rcj
