// スライダーの値を、キーボードで数字を打ち込んで決めるときの文字の扱い
#pragma once
#include <algorithm>
#include <cstdlib>
#include <string>

namespace rcj {

// 打たれた 1 文字（Unicode の番号）を、数に使える半角の文字にする。使えない文字なら 0。
// 日本語入力のまま打った全角の数字・点・マイナスも受け付ける
inline char numberChar(int codepoint) {
    if ((codepoint >= '0' && codepoint <= '9') || codepoint == '.' || codepoint == '-') return (char)codepoint;
    if (codepoint >= 0xFF10 && codepoint <= 0xFF19) return (char)('0' + codepoint - 0xFF10);  // ０〜９
    if (codepoint == 0xFF0E || codepoint == 0x3002) return '.';                             // ． 。
    if (codepoint == 0xFF0D || codepoint == 0x2212) return '-';                             // － −
    return 0;
}

// 打ち込んだ文字を数にする。lo〜hi の外なら端に寄せる。数として読めなければ false
inline bool parseNumber(const std::string& s, double lo, double hi, double& out) {
    if (s.empty()) return false;
    char* end = nullptr;
    double v = std::strtod(s.c_str(), &end);
    if (end == s.c_str() || *end != '\0') return false;  // 読めない・後ろに余計な文字がある
    out = std::clamp(v, lo, hi);
    return true;
}

// 1 コマを描き終わったあとの、打ち込み中のスライダーの番号（-1 = 打ち込んでいない）。drawn: そのスライダーをこのコマで描いたか
inline int typingAfterFrame(int typing, bool drawn) {
    return drawn ? typing : -1;  // 描かれなくなったら、打ち込みを終わりにする
}

}  // namespace rcj
