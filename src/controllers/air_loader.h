// 組み立て済みの AIR の実機プログラム（共有ライブラリ。やり取りの形は src/firmware/fw_api.h）を、頭脳として読み込む。
// 開発用（air_firmware.cpp。その場でビルドする）と、配る版の「AIR（対戦用）」（opponents/air/ に入れた組み立て済みのもの）の両方が使う
#pragma once
#include <memory>
#include <string>
#include <vector>

#include "air_firmware.h"

namespace rcj {

// lib を 1 台ぶんだけ読み込む（copyDir に写しを作る）。team はゴールの色を決めるのに使う（チーム 0 は自ゴールが青）。
// 読み込めなければ nullptr
std::unique_ptr<Controller> loadAirLibrary(const std::string& lib, AirRole role, int team, const std::string& copyDir);

// ---- AIR（対戦用） ----
// 配る版では、AIR のソースの代わりに、組み立て済みのものを opponents/air/<版>/<OS>/ に入れてある（air_attack / air_defence）。
// 版の名前は「2026-12」のような年と月。dir は opponents/air の場所（試すときだけ変える）
std::string airOpponentDir();
bool isAirOpponentVersion(const std::string& s);  // 「2026-12」の形か（git のコミット番号と見分ける）
std::string airOpponentLabel(const std::string& version);  // 画面に出す名前（「12月(引退後)」。決めていない版は「2027 年 1 月の版」）
// この OS で使える版の一覧。新しい順。機体によって、入っている版が違うことがある
std::vector<AirVersion> listAirOpponents(AirRole role, const std::string& dir = airOpponentDir());
// 使うファイル。version が空か、その機体に無い版なら、いちばん新しい版。1 つも無ければ空
std::string airOpponentPath(AirRole role, const std::string& version = "", const std::string& dir = airOpponentDir());
bool airOpponentAvailable(AirRole role);
std::unique_ptr<Controller> makeAirOpponent(AirRole role, int team, const std::string& version = "");

// このビルドで AIR の頭脳を選べるか（開発用ならビルドしてあるとき、配る版なら対戦用が入っているとき）
bool airUsable();

}  // namespace rcj
