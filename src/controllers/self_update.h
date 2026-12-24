// シミュレーター自身の更新。git clone で入れたフォルダを、GitHub（取ってきた元）の新しい版にそろえる
#pragma once
#include <string>

namespace rcj {

struct UpdateCheck {
    bool ok = false;    // 調べられた（git で管理されていて、取ってきた元がある）
    int behind = 0;     // 取ってきた元のほうが進んでいるコミットの数（0 なら最新）
    std::string error;  // 調べられなかった理由
    bool needsBuild = false;  // 取り込んだが、まだ作り直せていない（前の更新が途中で失敗した）
};

// repo の取ってきた元に新しい版があるかを調べる（git fetch してから数える）
UpdateCheck checkForUpdate(const std::string& repo);

// repo を取ってきた元の新しい版にそろえる（git pull --ff-only）。
// 保存していない変更があるとき、手元にしかないコミットがあって並べられないときは、何も変えずに false（log に理由）
bool pullUpdate(const std::string& repo, std::string& log);

// 取り込んだ版を作り直せたので、「作り直しが必要」の印を消す
void updateBuilt(const std::string& repo);

// シミュレーター本体（rcj_sim）を作り直す。Windows では動いている exe の名前を先に変えておく（上書きできないため）
bool buildSimulator(std::string& log);

// 作り直したシミュレーターを、同じ引数で開き直す（今のプログラムはこのあと終わる）
void restartSimulator(int argc, char** argv);

// 前回の更新で名前を変えた古い exe を消す（Windows だけ。起動のときに呼ぶ）
void removeOldExecutable();

// path が、repo に入っているお手本（examples/ の下の、git で管理しているファイル）か。
// 書き換えると「保存していない変更」になって更新できなくなるので、上書きしないように確かめる
bool isBundledExample(const std::string& path, const std::string& repo);

// シミュレーターのフォルダ（git clone したところ）
std::string simulatorRepo();

}  // namespace rcj
