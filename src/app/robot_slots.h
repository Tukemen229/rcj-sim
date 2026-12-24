// 右の欄の機体の一覧（A0, D0, A1, D1）の「有効」から、チームごとの台数と役割を決める
#pragma once

#include <string>

namespace rcj {

// 並びは A0, D0, A1, D1（チーム * 2 + 役割。役割 0 = アタッカー、1 = ディフェンス）
struct TeamPick {
    int count = 0;               // 置く台数（0〜2）
    bool defenderFirst = false;  // 1 台のとき、ディフェンスを置くか
};

inline TeamPick teamPick(const bool on[4], int team) {
    const bool a = on[team * 2], d = on[team * 2 + 1];
    return {(int)a + (int)d, d && !a};
}

// slot の有効を切り替えてよいか。試合は各チーム 1 台は残す。練習は全体で 1 台は残す
inline bool canToggle(const bool on[4], int slot, bool practice) {
    if (!on[slot]) return true;  // 有効にするのはいつでもよい
    const int team = slot / 2;
    const int left = practice ? (int)on[0] + on[1] + on[2] + on[3] : (int)on[team * 2] + on[team * 2 + 1];
    return left > 1;
}

// 画面に出す機体の名前。見分け用の名前（A0, D0, A1, D1。ログ・設定ファイル・起動の引数で使う）はそのままで、
// 表示だけを BLUE1, BLUE2, YELLOW1, YELLOW2 にする。知らない名前はそのまま返す
inline std::string displayName(const std::string& label) {
    static const char* kIds[4] = {"A0", "D0", "A1", "D1"};
    static const char* kNames[4] = {"BLUE1", "BLUE2", "YELLOW1", "YELLOW2"};
    for (int i = 0; i < 4; i++)
        if (label == kIds[i]) return kNames[i];
    return label;
}

}  // namespace rcj
