// 1 チームぶんの設定（どの頭脳を載せるか、ロボットの形）と、それを書いたチームの設定ファイルの読み込み。
// ファイルの書き方は docs/team-file.md、お手本は examples/teams/
#pragma once
#include <string>

#include "sim/world.h"

namespace rcj {

// 頭脳の種類。Air は AIR の実機プログラム（無改造）、Plugin はほかのチームが差し込んだ頭脳（include/rcj_brain.h）。
// 使えないときはお手本に切り替わる
enum class Brain { Sample, Air, Plugin };

// 1 台ぶんの形と速さ。custom_shape が false なら Params の形を使う。速さなどは 0 なら既定の値
struct RobotSetup {
    bool custom_shape = false;
    RobotShape shape;
    double max_wheel_speed = 0;  // モーター値 255 のときの車輪の速さ [m/s]
    double max_accel = 0;        // 加速度の上限 [m/s²]
    double dribble_accel = 0;    // ドリブラーが引き留める力の上限 [m/s²]（0 なら上限なし）
    double cam_delay = 0;        // カメラの遅れ [s]
    double max_brake = 0;        // ブレーキの上限 [m/s²]（0 なら加速度の上限と同じ）
    double kick_speed = 0;       // キック直後のボールの速さ [m/s]
    double delay = -1;           // 処理の遅れ [s]（0 より小さければ書いていない = 既定）
    double front_cam_fov = 0;    // 前カメラの視野角 [度]（0 なら既定）
    double back_cam_fov = 0;     // 後ろカメラの視野角 [度]（0 なら既定）
};

// 1 チームぶんの頭脳と形。[0] = アタッカー、[1] = ディフェンス
struct TeamBrain {
    Brain kind = Brain::Sample;
    // Air のとき: 機体ごとの版（空なら開発中のフォルダのいまのファイル。buildAirVersion() で作ったコミットならその版）
    std::string commit[2];
    // Plugin のとき: 機体ごとの頭脳の場所（共有ライブラリのファイル、CMakeLists.txt のあるフォルダ、.py のファイル）か、
    // 「run: コマンド」（別のプログラムとして動かす）。空ならお手本
    std::string plugin[2];
    RobotSetup robot[2];
    std::string name;  // チームの名前（設定ファイルの name）。無ければ空
    bool double_attacker = false;  // ダブルアタッカー: [defender] の機体もアタッカーの頭脳で動かす（形と速さは [defender] のまま）
    std::string dir;   // 「run: コマンド」を動かすフォルダ（読み込んだ設定ファイルのフォルダ）。無ければ空
    TeamBrain(Brain b = Brain::Sample) : kind(b) {}
};

// チームの設定ファイルを読む。頭脳の場所は、ファイルからの相対パスなら絶対パスに直す。
// 書き方がおかしければ false（err に「何行目がどうおかしいか」）
bool loadTeamFile(const std::string& path, TeamBrain& out, std::string& err);

// チームの設定ファイルに、機体ごとの形と速さを書く（画面で編集したものを保存する）。
// ファイルがあれば、形と速さの行だけを書き直す（メモの行や name・brain の行はそのまま）。
// 無ければ新しく作る（name と brain も書く）。速さが 0 の項目は書かない
bool saveTeamFile(const std::string& path, const TeamBrain& team, std::string& err);

// いまのチームを、設定ファイルとして書き出す。前からあるファイルなら、中身を全部置き換える（name と brain も新しくなる）
bool exportTeamFile(const std::string& path, const TeamBrain& team, std::string& err);

// チームの設定を path に保存する。current は、いま使っている設定ファイル（無ければ空）。
// path が current なら形と速さの行だけを書き直し、別のファイルなら全部を書く（前からある別のチームの頭脳や名前を残さない）
bool saveTeamAs(const std::string& path, const std::string& current, const TeamBrain& team, std::string& err);

// 保存する画面で決めた場所を、設定ファイルの名前にする（.team で終わっていなければ足す）。やめたとき（空）は空のまま。
// 足した名前のファイルがもうあれば、黙って上書きしないように空を返す（err に理由）
std::string teamSavePath(const std::string& picked, std::string& err);

// 配る版の AIR（対戦用）のチーム。形と速さは、dir（opponents/air）の air.team の値。無ければ既定の値。
// version は「2026-12」のような版（空ならいちばん新しい版）
TeamBrain airOpponentTeam(const std::string& version, const std::string& dir);

}  // namespace rcj
