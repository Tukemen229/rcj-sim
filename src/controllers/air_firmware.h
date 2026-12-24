// AIR の実機プログラム（無改造）を頭脳として使う。
// 実機プログラムは別の共有ライブラリにコンパイルしてあり、ロボット 1 台ごとに別々に読み込む
// （実機コードは「マイコン 1 個に自分 1 人」の前提で書かれているため、台ごとに分ける必要がある）。
#pragma once
#include <memory>
#include <string>
#include <vector>

#include "git_version.h"
#include "sim/controller.h"

namespace rcj {

enum class AirRole { Attack, Defence };

// どの版の実機プログラムを使うか。
//   Dev       = local.cmake で指定した、開発中のプロジェクト（指定がなければ Reference と同じもの）
//   Reference = reference/ にあるアップロード版。開発中の変更に左右されないので、テストはこちらを使う
enum class AirSource { Dev, Reference };

// AIR の実機プログラムを動かす部品が入っているか（入っていないビルドでは air_firmware_none.cpp が代わりになり、false）
bool airFirmwareSupported();

// 実機プログラムがビルドされていなければ false（プロジェクトが見つからないときなど）。
// 機体を指定しなければ、どちらか 1 台ぶんでもあれば true（無い機体はお手本で動く）
bool airFirmwareAvailable(AirSource src = AirSource::Dev);
bool airFirmwareAvailable(AirRole role, AirSource src = AirSource::Dev);

// team はゴールの色を決めるのに使う（チーム 0 は自ゴールが青）。読み込めなければ nullptr。
// 読み込むたびに、そのときビルドされているファイルを使う（再ビルドしたら、作り直したロボットから新しい版になる）。
// commit を指定すると、buildAirVersion() でビルドしておいたその版を使う（空なら src の版）
std::unique_ptr<Controller> makeAirFirmware(AirRole role, int team, AirSource src = AirSource::Dev,
                                            const std::string& commit = "");

// ---- ブランチやコミットごとの版 ----
// 開発中のフォルダが git で管理されていれば、その中の好きな版を選べる。
// 選んだ版は git から build/fw_versions/ の下へ取り出してビルドするので、開発中のフォルダには何も書き込まない
using AirVersion = GitVersion;

// 選べる版の一覧（ブランチ、続いて新しい順のコミット）。git で管理されていなければ空
std::vector<AirVersion> listAirVersions(AirRole role, int maxCommits = 40);

// ref の版を取り出してビルドする（2 回目からは変わったところだけ）。終わるまで戻らない。
// 成功したら commit にその版のコミット番号（40 文字）を入れる。ブランチなら、いまの先頭のコミットになる
bool buildAirVersion(AirRole role, const std::string& ref, std::string& commit, std::string& log);

// 開発中のプロジェクトのフォルダ。設定されていなければ空
const char* airFirmwareSourceDir(AirRole role);
// reference/ にあるアップロード版のフォルダ
const char* airFirmwareReferenceDir(AirRole role);

// 開発中のプロジェクトのフォルダを変える。src/main.cpp が無いフォルダや、つなぎ役が使う部品（BALL.h や MOTOR.h など）が
// lib/ に無いフォルダ（2026 年版の AIR_MAIN_DCX / RE とも 2025 年版とも違う基板のプログラム）なら false
// （err に理由。部品なら「missing: 足りないもの」）。
// src/ の中を選んだときは、その 1 つ上をプロジェクトとみなす。
// 選んだ場所は local.cmake に書くので、次に起動したときも使われる。反映されるのは次の rebuildAirFirmware() から
bool setAirFirmwareSourceDir(AirRole role, std::string dir, std::string& err);

// 開発中の実機プログラムを作り直す（フォルダを変えていれば cmake の設定から、そのあと cmake --build を動かす）。
// 終わるまで戻らない。log にはコンパイラの出力がそのまま入る。成功したら true
bool rebuildAirFirmware(std::string& log);

}  // namespace rcj
