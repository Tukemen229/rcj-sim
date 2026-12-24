// 浮かぶ使い方の囲み（「？」で開くもの）を開いているときに、クリックをどう扱うか
#pragma once

namespace rcj {

struct PopupClick {
    bool eat = false;    // このクリックをほかのボタンやフィールドに渡さない
    bool close = false;  // 囲みを閉じる
};

// shown: 囲みが出ている、inBox: 囲みの上を押した、onButton: 開いた「？」ボタンの上を押した
inline PopupClick popupClick(bool shown, bool inBox, bool onButton) {
    if (!shown || onButton) return {};
    return {true, !inBox};
}

}  // namespace rcj
