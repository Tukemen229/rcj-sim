// 上から見た 2D の画面でシミュレーターを動かす。操作は右側のボタンか、ボタンに書いてあるキーで行う。
//   試合モード: 2 対 2。自動審判の入・切と、手動の判定（退場・復帰・進展なし）ができる
//   練習モード: ロボット 1 台とボールだけ。回り込みなどの動きを軌跡つきで確かめる
// 使い方: rcj_sim [--seed N] [--practice] [--blue 台数] [--yellow 台数] [--sample] [--speed 速さ] [--size 幅 高さ] [--shot ファイル名.png 秒数]
//   ウィンドウは端をつかんで広げられる。左上の緑のボタンでフルスクリーンになり、フィールドがそのぶん大きくなる
//   --speed は全機体の最高速（モーター値 255 のときの速さ [m/s]）の初期値。画面下のスライダーで機体ごとに変えられる
//   --manual は自動審判を切った状態で始める
//   --no-friction は摩擦なしモード（置いた・投げたボールがロボットに触れるまで減速しない）で始める
//   --show-cams は全機体のカメラの視野表示を入にした状態で始める
//   --log は右の欄を「ログ」タブ（審判ログ）にした状態で始める。--robot-log はロボットの行動ログにした状態で始める
//   --sample は両チームともお手本の頭脳で始める（既定は 青 = AIR の実機プログラム（無ければお手本）、黄 = お手本）
//   「機体の設定変更 [E]」の窓で、AIR の実機プログラムのフォルダや版、ほかのチームが差し込む頭脳（include/rcj_brain.h）、
//   チームの設定ファイルとロボットの形を選べる。「連続対戦 [S]」の窓で、何試合も続けて動かして強さを比べられる
//   プログラムを書き換えたら「再ビルド [U]」で作り直して、最初からやり直せる
//   --shot は指定した秒数だけ進めてから画面を画像に保存して終了する（動作確認用。版のビルドや連続対戦はその前に終わらせる）
//   起動したときは止まっている（「再生 [SPACE]」で動かす）。--play は、動いた状態で始める
//   --versions は「機体の設定変更」の窓を開いた状態で始める
//   --edit-shape 色 は、そのチームのロボットの形の編集の窓を開いた状態で始める
//   --pick 色 機体 版 は、起動したらその版を選ぶ（例: --pick yellow defence new_idea。色は blue / yellow、機体は attack / defence）
//   （その欄に --brain で頭脳を差し込んであれば、差し込んだ頭脳の git の版を選ぶ）
//   --brain 色 機体 場所 は、起動したらその頭脳を差し込む（場所は CMakeLists.txt のあるフォルダか共有ライブラリのファイル）
//   --team 色 ファイル は、起動したらそのチームの設定ファイル（頭脳とロボットの形。docs/team-file.md）を読み込む。
//   指定しなければ、前に画面で選んだ設定ファイル（local.ini に書いてある）を読み込む
//   --series は、起動したら連続対戦の窓を開いて始める（--pick や --brain があれば、そのビルドが済んでから）
#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "air_setup.h"
#include "controllers/air_loader.h"
#include "controllers/self_update.h"
#include "dialog_command.h"
#include "file_dialog.h"
#include "local_settings.h"
#include "number_input.h"
#include "playback.h"
#include "robot_slots.h"
#include "history.h"
#include "popup.h"
#include "raylib.h"
#include "scenario.h"
#include "swap_sides.h"
#include "ui_scale.h"

using namespace rcj;

namespace {

int gWinW = 1280, gWinH = 820;  // ウィンドウの大きさ。広げたりフルスクリーンにしたりすると変わる
const int kMinW = 1100, kMinH = 760;  // これより小さくはできない（右の欄と下の帯が収まる大きさ）
const int kPanelW = 250;                        // 右側の操作・情報欄の幅
const float kStripH = 58;  // フィールドの下の帯の高さ（2 段）
double gScale = 1;   // 1m あたりの画素数
// 画面の大きさの倍率。Windows で表示の倍率を 150% や 200% にしている PC（Surface など）では、
// ボタンや文字がそのぶん小さく見えるので、全体を拡大して描く（下の座標はすべて拡大する前の大きさ）
float gUi = 1;
Vector2 gOrigin = {};  // フィールドの中心の画面上の位置

// ウィンドウの大きさに合わせてフィールドの縮尺と位置を決め直す（毎フレーム呼ぶ）。
// 右の欄と下の帯の大きさはそのままで、広がったぶんはフィールドが大きくなる
void updateLayout(int winW, int winH) {
    gWinW = winW;
    gWinH = winH;
    // 横幅と、帯を除いた高さの両方に収まる大きさにする
    gScale = std::min((gWinW - kPanelW) / 2.53, (gWinH - kStripH - 8) / 1.86);
    gOrigin = {(gWinW - kPanelW) / 2.0f, (gWinH - kStripH) / 2.0f};  // 下にスピード表示の帯があるぶん上へ寄せる
}

// これより大きくすると、最小の大きさのウィンドウが画面に収まらない倍率
float fitUiScale() {
    int m = GetCurrentMonitor();
    return std::min(GetMonitorWidth(m) * 0.95f / kMinW, GetMonitorHeight(m) * 0.88f / kMinH);
}

// 倍率を変える（25% きざみ。画面に収まる大きさまで）。ウィンドウがそのぶん大きくなるように、最小の大きさも直す
void setUiScale(float s) {
    gUi = std::max(kUiMin, std::min(std::round(s * 4) / 4, std::floor(fitUiScale() * 4) / 4));
    SetMouseScale(1 / gUi, 1 / gUi);  // マウスの位置も、拡大する前の座標で受け取る
    SetWindowMinSize((int)(kMinW * gUi), (int)(kMinH * gUi));
}

// 手で決めていないとき（gLocal.uiScale が 0）の倍率: 窓の大きさに対する割合（窓を広げると、ボタンや文字も同じ割合で大きくなる）。
// 窓は小さくもできるよう、最小の大きさは倍率に合わせず、いちばん小さい倍率のときの大きさにする
void setRatioUiScale() {
    gUi = ratioUiScale((float)GetScreenWidth(), (float)GetScreenHeight());
    SetMouseScale(1 / gUi, 1 / gUi);
    SetWindowMinSize((int)(kMinW * kUiMin), (int)(kMinH * kUiMin));
}

// 起動したときの窓の大きさの倍率: Windows の表示の倍率に合わせる。ただし画面に収まらないほど大きくはしない
// （Mac は OS が拡大してくれるので 1 のまま）
float autoUiScale() {
#ifdef __APPLE__
    return 1;
#else
    return std::max(1.0f, GetWindowScaleDPI().x);  // 画面に収まるかは setUiScale で見る
#endif
}

Vector2 toScreen(Vec2 p) { return {gOrigin.x + (float)(p.x * gScale), gOrigin.y - (float)(p.y * gScale)}; }
Vec2 toWorld(Vector2 s) { return {(s.x - gOrigin.x) / gScale, (gOrigin.y - s.y) / gScale}; }
float px(double meters) { return (float)(meters * gScale); }

// ボールを転がす操作（パチンコ式）: 引いた向きと逆へ、引いた長さ [m] × kThrowGain の速さ [m/s] で転がす。
// kThrowMax で頭打ち。ほとんど引かずに（kThrowMinDrag 未満で）離したら置くだけ
const double kThrowGain = 4.0, kThrowMax = 4.0, kThrowMinDrag = 0.02;

// コートは濃く、彩度を落とした緑（ロボットとボールの色が目立つように）
const Color kGreen = {38, 82, 56, 255};
const Color kOuter = {30, 62, 44, 255};
const Color kFaintWhite = {235, 235, 235, 120};  // センターサークルと中立点（薄い白）
const Color kTeam[2] = {{70, 130, 255, 255}, {255, 210, 60, 255}};

// 日本語を出せるフォント。見つからなければ raylib 標準の英字フォントで英語表示にする。
// kUiChars には画面に出す文字をすべて入れておく（tools/update_ui_chars.py が L("...") から集めて書き換える）
Font gFont;
bool gJapanese = false;
const char* kUiChars =
    "0123456789 abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ.,:;+-*/()[]<>%=_!?'\"|^v#"
    "²μ…←↑→↓↺▶▼、。「」あいうえおかがきぎくぐけげこごさしじすせそただちっつてでとどなにのはばびぶへべほまみむめもやよらりるれろわをんァアィイェエォオカキクグコゴサシジスセタダチッデトドナビフブプホボマミムメモラリルレロン・ー一上下中了付件位体何作使保個倍値停元充先入全公共内再処出分切初判別刻前加効動勝半印参反取口台右合同名向含品回囲固型基場壁士変外大失始子字存完定実審対左差巻帰常幅年度引強形役径待後得復応性意態戦戻所手打投押持接換摩撃操擦攻敗数新方旋既時更書替最有本板様橙機欄止比決消深減準滑点無照片版状率理生用画白目直相矢確示秒移空立管範約終組続線編練置習能脳自色行表見視角解触記設試詳認読調足距跡車軌転輪込近追退送逆通速連進遅選部重野録閉開間除集離電青面頭高黄（）？";  // UI_CHARS

// 日本語のフォントの候補（上から順に、ある物を使う）
const char* kFontPaths[] = {
    "/System/Library/Fonts/Supplemental/Arial Unicode.ttf",  // Mac
    "C:/Windows/Fonts/meiryo.ttc",                           // Windows（メイリオ）
    "C:/Windows/Fonts/YuGothM.ttc",                          // Windows（游ゴシック）
    "C:/Windows/Fonts/msgothic.ttc",                         // Windows（MS ゴシック）
    "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc",  // Linux（Noto Sans CJK）
    "/usr/share/fonts/noto-cjk/NotoSansCJK-Regular.ttc",
    "/usr/share/fonts/google-noto-cjk/NotoSansCJK-Regular.ttc",
    "/usr/share/fonts/truetype/fonts-japanese-gothic.ttf",
};
std::vector<unsigned char> gFontData;  // フォントのファイルの中身（.ttc は 1 つ目のフォントだけの形に直したもの）
std::vector<int> gGlyphs;  // いまのフォントに入っている文字

uint32_t be32(const unsigned char* p) { return (uint32_t)p[0] << 24 | p[1] << 16 | p[2] << 8 | p[3]; }

// .ttc（いくつかのフォントを 1 つにまとめたファイル）を、1 つ目のフォントの .ttf として読めるようにする。
// .ttc の中の表の位置はファイルの先頭から数えてあるので、1 つ目のフォントの目次を先頭に写すだけでよい
bool ttcToTtf(std::vector<unsigned char>& d) {
    if (d.size() < 16 || std::memcmp(d.data(), "ttcf", 4)) return true;  // .ttc ではない
    uint32_t off = be32(&d[12]);
    if (off + 12 > d.size()) return false;
    uint32_t n = (uint32_t)d[off + 4] << 8 | d[off + 5];  // 表の数
    uint32_t dirSize = 12 + 16 * n;
    if (off + dirSize > d.size()) return false;
    for (uint32_t i = 0; i < n; i++)  // 写した目次が、表の中身に重ならないこと
        if (be32(&d[off + 12 + 16 * i + 8]) < dirSize) return false;
    std::memmove(d.data(), d.data() + off, dirSize);
    return true;
}

bool loadFontFile() {
    for (const char* path : kFontPaths) {
        if (!FileExists(path)) continue;
        int size = 0;
        unsigned char* data = LoadFileData(path, &size);
        if (!data) continue;
        gFontData.assign(data, data + size);
        UnloadFileData(data);
        if (ttcToTtf(gFontData)) return true;
    }
    gFontData.clear();
    return false;
}

// フォントの「上下の余白を含めた高さ ÷ 文字の大きさ」。raylib は文字の大きさをこの高さで決めるので、
// フォントによって文字の見た目の大きさが変わる。画面は Mac の Arial Unicode（1.34）で並べてあるので、それに揃える
float fontHeightRatio() {
    const std::vector<unsigned char>& d = gFontData;
    if (d.size() < 12) return 1.34f;
    uint32_t n = (uint32_t)d[4] << 8 | d[5], head = 0, hhea = 0;
    for (uint32_t i = 0; i < n && 12 + 16 * i + 16 <= d.size(); i++) {
        const unsigned char* e = &d[12 + 16 * i];
        if (!std::memcmp(e, "head", 4)) head = be32(e + 8);
        if (!std::memcmp(e, "hhea", 4)) hhea = be32(e + 8);
    }
    if (!head || !hhea || head + 20 > d.size() || hhea + 8 > d.size()) return 1.34f;
    int upm = d[head + 18] << 8 | d[head + 19];
    int asc = (int16_t)(d[hhea + 4] << 8 | d[hhea + 5]), desc = (int16_t)(d[hhea + 6] << 8 | d[hhea + 7]);
    return upm > 0 && asc - desc > 0 ? (float)(asc - desc) / upm : 1.34f;
}

// gGlyphs の文字でフォントを作り直す（拡大して描いてもぼやけないよう、倍率に合わせて大きく作る）
bool reloadFont() {
    const int base = (int)std::lround(36 * std::max(1.0f, gUi));
    Font f = LoadFontFromMemory(".ttf", gFontData.data(), (int)gFontData.size(), (int)std::lround(base * fontHeightRatio() / 1.34f),
                                gGlyphs.data(), (int)gGlyphs.size());
    if (f.texture.id == 0) return false;
    f.baseSize = base;  // 文字の見た目の大きさを Arial Unicode と同じにする
    GenTextureMipmaps(&f.texture);  // 小さく縮めて描いても、細い線が消えないように
    SetTextureFilter(f.texture, TEXTURE_FILTER_TRILINEAR);
    if (gJapanese) UnloadFont(gFont);
    gFont = f;
    return true;
}

void loadUiFont() {
    gFont = GetFontDefault();
    if (!loadFontFile()) return;
    int count = 0;
    int* cps = LoadCodepoints(kUiChars, &count);
    gGlyphs.assign(cps, cps + count);
    UnloadCodepoints(cps);
    for (int c = 32; c < 127; c++) gGlyphs.push_back(c);  // 英数字と記号は全部（パスやエラーの文に出る）
    std::sort(gGlyphs.begin(), gGlyphs.end());
    gGlyphs.erase(std::unique(gGlyphs.begin(), gGlyphs.end()), gGlyphs.end());
    gJapanese = reloadFont();
}

// コミットの説明やエラーの文など、あらかじめ分からない文字を出す前に呼ぶ。足りない字があればフォントに足す
void ensureGlyphs(const std::string& t) {
    if (!gJapanese) return;
    int count = 0;
    int* cps = LoadCodepoints(t.c_str(), &count);
    bool added = false;
    for (int i = 0; i < count; i++) {
        auto it = std::lower_bound(gGlyphs.begin(), gGlyphs.end(), cps[i]);
        if (it != gGlyphs.end() && *it == cps[i]) continue;
        gGlyphs.insert(it, cps[i]);
        added = true;
    }
    UnloadCodepoints(cps);
    if (added) reloadFont();
}

// 先頭から n 文字（バイトではなく文字）だけ残す。切ったら「…」を付ける
std::string clip(const std::string& t, int n) {
    size_t i = 0;
    for (int k = 0; k < n && i < t.size(); k++) {
        i++;
        while (i < t.size() && ((unsigned char)t[i] & 0xC0) == 0x80) i++;  // UTF-8 の続きのバイト
    }
    return i < t.size() ? t.substr(0, i) + "…" : t;
}

// 日本語が出せるなら jp、だめなら en を返す
const char* L(const char* jp, const char* en) { return gJapanese ? jp : en; }

void text(const char* t, float x, float y, float size, Color c) {
    DrawTextEx(gFont, t, {x, y}, size, gJapanese ? 0.0f : size / 10, c);
}

// クリックできるボタン。押された瞬間に true を返す。active は「いま選ばれている」ことを示す色にする
// 浮かぶ使い方の囲みが受け取ったクリックは、ほかのボタンやフィールドに渡さない（1 コマの最初に決める）
bool gClickEaten = false;
bool pressed(int b) { return !gClickEaten && IsMouseButtonPressed(b); }

bool button(Rectangle r, const char* label, bool active = false, float size = 16) {
    bool hover = CheckCollisionPointRec(GetMousePosition(), r);
    Color bg = active ? Color{70, 110, 200, 255} : hover ? Color{74, 74, 84, 255} : Color{52, 52, 60, 255};
    DrawRectangleRounded(r, 0.25f, 6, bg);
    Vector2 m = MeasureTextEx(gFont, label, size, gJapanese ? 0.0f : size / 10);
    text(label, r.x + (r.width - m.x) / 2, r.y + (r.height - m.y) / 2, size, RAYWHITE);
    return hover && pressed(MOUSE_BUTTON_LEFT);
}

// 「？」ボタン。押すと id の使い方を開く・閉じる（もう一度押すと閉じる）
void helpButton(int& open, int id, Rectangle q) {
    if (button(q, L("？", "?"), open == id, 13)) open = open == id ? 0 : id;
}

// 「？」で開く使い方の囲み（その場に差し込む形。y を囲みの下へ進める）
void helpBox(const std::vector<const char*>& lines, float x, float& y, float wid) {
    const float lh = 16, hgt = lines.size() * lh + 10;
    DrawRectangleRounded({x, y, wid, hgt}, 0.08f, 6, {44, 44, 52, 255});
    float ly = y + 5;
    for (const char* l : lines) {
        text(l, x + 6, ly, 12, {220, 220, 228, 255});
        ly += lh;
    }
    y += hgt + 6;
}

// ほかの物の上に浮かせて出す使い方（下のスライダーや、機体の設定変更の窓）。描くのは 1 コマの最後
std::vector<const char*> gFloatHelp;
Rectangle gFloatAt = {};  // 「？」ボタンの場所。囲みはこの上（入りきらなければ下）に出す
bool gFloatShown = false;  // 前のコマで囲みを出したか（そのときの囲みと「？」ボタンの場所）
Rectangle gFloatBox = {}, gFloatButton = {};

void floatHelp(int open, int id, Rectangle q, std::vector<const char*> lines) {
    if (open != id) return;
    gFloatHelp = std::move(lines);
    gFloatAt = q;
}

void drawFloatHelp() {
    if (gFloatHelp.empty()) return;
    const float lh = 17, size = 13;
    float wmax = 0;
    for (const char* l : gFloatHelp) wmax = std::max(wmax, MeasureTextEx(gFont, l, size, gJapanese ? 0.0f : size / 10).x);
    const float bw = wmax + 20, bh = gFloatHelp.size() * lh + 14;
    float bx = std::clamp(gFloatAt.x + gFloatAt.width - bw, 4.0f, gWinW - bw - 4);
    float by = gFloatAt.y - bh - 6;
    if (by < 4) by = std::min(gFloatAt.y + gFloatAt.height + 6, gWinH - bh - 4);
    gFloatShown = true;
    gFloatBox = {bx, by, bw, bh};
    gFloatButton = gFloatAt;
    DrawRectangleRounded({bx, by, bw, bh}, 0.06f, 6, {44, 44, 52, 250});
    DrawRectangleRoundedLines({bx, by, bw, bh}, 0.06f, 6, {96, 96, 108, 255});
    float ly = by + 7;
    for (const char* l : gFloatHelp) {
        text(l, bx + 10, ly, size, {226, 226, 232, 255});
        ly += lh;
    }
    gFloatHelp.clear();
}

void drawField(const World& w) {
    const FieldSpec& f = w.field;
    Vector2 tl = toScreen({-f.total_len / 2, f.total_wid / 2});
    DrawRectangleV(tl, {px(f.total_len), px(f.total_wid)}, kOuter);
    Vector2 il = toScreen({-f.line_len / 2, f.line_wid / 2});
    DrawRectangleV(il, {px(f.line_len), px(f.line_wid)}, kGreen);

    // ゴールの中を、守るチームの色で塗る
    for (int team = 0; team < 2; team++) {
        double sgn = team == 0 ? -1 : 1;
        double x0 = sgn > 0 ? f.line_len / 2 : -f.line_len / 2 - f.goal_d;
        DrawRectangleV(toScreen({x0, f.goal_w / 2}), {px(f.goal_d), px(f.goal_w)}, Fade(kTeam[team], 0.8f));
    }
    // 線は両端を太さの半分だけ伸ばして描く（角が欠けない）。壁（ゴール枠）を先に描き、白線の上にはみ出して見えないようにする
    auto segment = [](const Segment& s, float thick, Color c) {
        Vector2 a = toScreen(s.a), b = toScreen(s.b);
        float dx = b.x - a.x, dy = b.y - a.y, len = std::sqrt(dx * dx + dy * dy);
        if (len > 0) {
            float ex = dx / len * thick / 2, ey = dy / len * thick / 2;
            a = {a.x - ex, a.y - ey};
            b = {b.x + ex, b.y + ey};
        }
        DrawLineEx(a, b, thick, c);
    };
    for (const Segment& s : w.walls) segment(s, 3, {18, 22, 20, 255});
    for (const Segment& s : w.lines) segment(s, px(f.line_thick), RAYWHITE);

    // センターサークルと中立点（薄い白。サークルは太め）。どちらもラインセンサーは反応しない
    const float cr = px(f.center_circle_d / 2);
    DrawRing(toScreen({0, 0}), cr - 1.5f, cr + 1.5f, 0, 360, 96, kFaintWhite);
    for (Vec2 spot : w.neutralSpots()) DrawCircleV(toScreen(spot), 3.5f, kFaintWhite);
}

// 正面のかき込み口を、下の色（bg）で切り抜いて縁を描く。c = ロボットの中心、ang = 正面の向き（画面の角度 [度]。右 0・時計回り）、
// scale = 1 m の画素数
void drawPocket(const RobotShape& sh, Vector2 c, float ang, float scale, Color bg) {
    if (!sh.hasPocket()) return;
    const float a = ang * DEG2RAD;
    const Vector2 f = {std::cos(a), std::sin(a)}, rt = {-f.y, f.x};
    auto at = [&](double fx, double ry) {
        return Vector2{c.x + (float)((f.x * fx + rt.x * ry) * scale), c.y + (float)((f.y * fx + rt.y * ry) * scale)};
    };
    const double x0 = sh.radius - sh.pocket_depth, hw = sh.pocket_width / 2, x1 = sh.radius + 0.01;
    const double xe = hw < sh.radius ? std::sqrt(sh.radius * sh.radius - hw * hw) : x0;  // 横の壁が外周に出るところ
    const float len = (float)((x1 - x0) * scale), wid = (float)(2 * hw * scale);
    Vector2 mid = at((x0 + x1) / 2, 0);
    DrawRectanglePro({mid.x, mid.y, len, wid}, {len / 2, wid / 2}, ang, bg);
    const Color edge = {20, 22, 30, 160};
    DrawLineEx(at(x0, -hw), at(x0, hw), 1.5f, edge);
    if (xe > x0) {
        DrawLineEx(at(x0, -hw), at(xe, -hw), 1.5f, edge);
        DrawLineEx(at(x0, hw), at(xe, hw), 1.5f, edge);
    }
}

void drawRobot(const World& w, const Robot& r) {
    Vector2 c = toScreen(r.pos);
    DrawCircleV(c, px(r.shape.radius), r.held ? Fade(kTeam[r.team], 0.6f) : kTeam[r.team]);  // 持ち上げ中は半透明（縁取りなし）
    drawPocket(r.shape, c, (float)(-r.theta * 180 / kPi), (float)gScale, kGreen);
    // 車輪が滑っている間は、外周をオレンジで囲む
    if (r.slipping) DrawRing(c, px(r.shape.radius) + 1, px(r.shape.radius) + 4, 0, 360, 32, ORANGE);
    // 正面を示す三角の印（先が正面。かき込み口があれば口の手前まで）
    {
        const Vec2 f{std::cos(r.theta), std::sin(r.theta)}, side{-f.y, f.x};
        const double R = r.shape.radius, tip = R - (r.shape.hasPocket() ? r.shape.pocket_depth : 0) - 0.012;
        const Vector2 a = toScreen(r.pos + f * tip), b = toScreen(r.pos + f * (tip - 0.45 * R) + side * (0.30 * R)),
                      d = toScreen(r.pos + f * (tip - 0.45 * R) - side * (0.30 * R));
        // raylib は画面で反時計回りの順に渡したときだけ描くので、回りの向きを見て並べる
        const bool ccw = (b.x - a.x) * (d.y - a.y) - (b.y - a.y) * (d.x - a.x) < 0;
        DrawTriangle(a, ccw ? b : d, ccw ? d : b, {20, 22, 30, 210});
    }
    // ラインセンサー（反応中は赤）
    for (int i = 0; i < r.shape.line_count; i++) {
        bool on = i < (int)r.last_sensor.line.size() && r.last_sensor.line[i];
        DrawCircleV(toScreen(w.lineSensorPos(r, i)), on ? 3.0f : 1.5f, on ? RED : DARKGRAY);
    }
    {   // 名前（BLUE1 など）は機体の上の外に、真ん中そろえで出す
        const std::string name = displayName(r.label);
        const float tw = MeasureTextEx(gFont, name.c_str(), 15, gJapanese ? 0.0f : 1.5f).x;
        text(name.c_str(), c.x - tw / 2, c.y - px(r.shape.radius) - 19, 15, RAYWHITE);
    }
}

int speedSlot(const std::string& label);

// その頭脳の機体にカメラがあるか。前カメラは実機のアタッカー機（Attack）だけ、後ろカメラは実機の 2 機とも
bool hasFrontCam(const Robot& r) {
    if (!r.ctrl) return false;
    std::string b = r.ctrl->name();
    return b.find("AIR") != std::string::npos && b.find("Attack") != std::string::npos;
}
bool hasBackCam(const Robot& r) { return r.ctrl && std::string(r.ctrl->name()).find("AIR") != std::string::npos; }

// カメラに映っているゴールの部分（前カメラは相手ゴール、後ろカメラは自ゴール）の向きを、カメラの範囲の扇形（半径 radius）の
// 中だけにピンクの扇形で示す。ほかのロボットの陰になった向きは抜ける
const Color kGoalSeen = {255, 40, 200, 255};
void drawGoalView(const World& w, const Robot& r, int which, bool strong, float radius) {
    double center = which == 0 ? 0.0 : w.p.back_cam_center_deg;
    double fov = which == 0 ? r.frontFov(w.p) : r.backFov(w.p);
    float mid = (float)(-(r.theta * 180.0 / kPi) + center);  // 画面上のカメラの向き（raylib は時計回りがプラス）
    Vector2 c = toScreen(r.pos);
    for (const GoalSpan& g : w.goalView(r, which == 1, center, fov)) {
        float lo = mid + (float)g.lo, hi = mid + (float)g.hi;
        DrawCircleSector(c, radius, lo, hi, 16, Fade(kGoalSeen, strong ? 0.5f : 0.35f));
        if (strong) DrawCircleSectorLines(c, radius, lo, hi, 16, kGoalSeen);
    }
}

// カメラの視野の範囲（扇形）。which: 0 = 前カメラ、1 = 後ろカメラ。
// shown[slot] が入の機体（A0, D0, A1, D1 の順）は濃く縁取りつきで強調表示する。
// lightAll のときは（スライダーを動かしている間）、入でない機体も薄く描く
void drawCameraViews(const World& w, int which, const bool shown[4], bool lightAll) {
    for (const Robot& r : w.robots) {
        if (!r.onField() || !(which == 0 ? hasFrontCam(r) : hasBackCam(r))) continue;
        int slot = speedSlot(r.label);
        bool strong = slot >= 0 && shown[slot];
        if (!strong && !lightAll) continue;
        const float fill = strong ? 0.38f : 0.25f;
        float heading = (float)-(r.theta * 180.0 / kPi);  // 画面上の向き（raylib は時計回りがプラス）
        Vector2 c = toScreen(r.pos);
        if (which == 0) {
            float half = (float)r.frontFov(w.p) / 2;
            DrawCircleSector(c, px(w.p.cam_ball_range), heading - half, heading + half, 32, Fade(YELLOW, fill));
            if (strong) DrawCircleSectorLines(c, px(w.p.cam_ball_range), heading - half, heading + half, 32, YELLOW);
        } else {
            float mid = heading + (float)w.p.back_cam_center_deg, half = (float)r.backFov(w.p) / 2;  // 後ろカメラは真後ろから 10 度ずれた向き
            DrawCircleSector(c, px(1.2), mid - half, mid + half, 32, Fade(SKYBLUE, fill * 0.9f));
            if (strong) DrawCircleSectorLines(c, px(1.2), mid - half, mid + half, 32, SKYBLUE);
        }
        drawGoalView(w, r, which, strong, px(which == 0 ? w.p.cam_ball_range : 1.2));
    }
}

void drawTrail(const std::vector<Vec2>& pts, Color c) {
    for (size_t i = 1; i < pts.size(); i++) {
        // ドラッグや置き直しで一気に飛んだ区間は線でつながない
        if ((pts[i] - pts[i - 1]).len() > 0.15) continue;
        DrawLineEx(toScreen(pts[i - 1]), toScreen(pts[i]), 2, c);
    }
}

// ロボットの名前（A0, D0, A1, D1）から、機体ごとの設定の番号 0〜3 を返す。該当しなければ -1
int speedSlot(const std::string& label) {
    if (label.size() != 2 || (label[1] != '0' && label[1] != '1')) return -1;
    if (label[0] != 'A' && label[0] != 'D') return -1;
    return (label[1] - '0') * 2 + (label[0] == 'D' ? 1 : 0);
}

// 行動ログで強調する「処理」1 種類ぶん。状態の変化は、どの頭脳のどの状態へ変わったかまで区別する
struct LogMark {
    RobotEvent::Kind kind;
    int to;             // State のときの変わった先の状態番号。それ以外は -1
    std::string brain;  // State のときの頭脳の名前。それ以外は空
    bool matches(const RobotEvent& e) const {
        if (e.kind != kind) return false;
        return kind != RobotEvent::State || (e.to == to && e.brain == brain);
    }
};

// 画面の操作状態
struct Ui {
    bool practice = false;         // false = 試合モード
    bool paused = true;  // 起動したときは止まっている（--play で動いた状態から始める）
    double speed = 1.0;
    int uiZoom = 0;                // 画面の大きさを変える（+1 大きく / -1 小さく / 2 Windows の倍率に戻す）。押された次の回に反映
    bool autoReferee = true;       // 試合モード: 自動審判
    double multipleDefenseTime = Params().multiple_defense_call_time;  // マルチプルディフェンスの状態が何秒続いたら取るか
    bool autoReturn = false;       // 練習モード: 白線の外に 3 秒いた機体を、内側の一番近い所へ自動で戻す
    bool ballFixed = false;        // 練習モード: ボールを固定する
    bool trailOn = true;           // 練習モード: 軌跡を描く
    bool frictionless = false;     // 摩擦なしモード: 置いた・投げたボールは、ロボットに触れるまで減速しない
    bool logOpen = false;          // 右の欄を「ログ」タブ（審判ログ）にしている
    int logScroll = 0;             // ログを何行ぶん前へさかのぼって見ているか（0 = 最新）
    bool logRobots = false;        // ログのタブで、審判ではなくロボットの行動を見ている
    int logRobot = 0;              // 行動ログを見ている機体（0〜3 = A0, D0, A1, D1）
    std::vector<LogMark> logMarks; // 行動ログで強調する処理（行をクリックして選ぶ）
    // フィールドの下のスライダーで変える値。初期値（= 基準値）は Params の既定値
    // 機体ごとの最高速（モーター値 255 のときの速さ [m/s]）。並びは A0, D0, A1, D1
    double robotSpeed[4] = {Params().max_wheel_speed, Params().max_wheel_speed, Params().max_wheel_speed, Params().max_wheel_speed};
    // 機体ごとの加速の鋭さ（加速度の上限 [m/s²]）。並びは同じ
    double robotAccel[4] = {Params().max_accel, Params().max_accel, Params().max_accel, Params().max_accel};
    // 機体ごとのキックの速さ（キック直後のボールの速さ [m/s]）。並びは同じ
    double robotKick[4] = {Params().kick_speed, Params().kick_speed, Params().kick_speed, Params().kick_speed};
    double ballFriction = Params().ball_friction; // ボールが転がって減速する強さ [m/s²]
    double omniDist200 = Params().omni_dist200_m;    // 距離を送る全方位カメラで、値が 200 になる本当の距離 [m]
    // 機体ごと（A0, D0, A1, D1）に、カメラの視野をフィールドに強調表示するか（帯の 5 段目のボタン）
    bool showFrontCam[4] = {false, false, false, false};
    bool showBackCam[4] = {false, false, false, false};
    // V キー: どれか 1 つでも入なら全部切、全部切なら全部入
    void toggleAllCamViews() {
        bool any = false;
        for (int i = 0; i < 4; i++) any = any || showFrontCam[i] || showBackCam[i];
        for (int i = 0; i < 4; i++) showFrontCam[i] = showBackCam[i] = !any;
    }
    // 機体の一覧の「有効」（並びは A0, D0, A1, D1）。試合と練習で別々に覚える
    bool matchOn[4] = {true, true, true, true};
    bool practiceOn[4] = {true, false, false, false};
    int openSlot = -1;   // 一覧でセンサー値を開いている機体（-1 = どれも閉じている）
    // 「？」で開いている使い方（0 = なし、1 = 操作、2 = 機体、3 = 設定、4 = 速さと審判 / 練習の道具、5 = ログ、
    // 6 = 下のスライダー、7 = 機体の設定変更の窓）
    int helpOpen = 0;
    int kickoffTeam = -1;  // キックオフのボタン: -1 = 中立、0 = 青、1 = 黄
    Brain brain[2] = {Brain::Air, Brain::Sample};  // チームごとの頭脳（青, 黄）
    // 差し込んだ頭脳のとき、どれを載せるか。[チーム][0 = アタッカー, 1 = ディフェンス]。
    // 共有ライブラリのファイルか、CMakeLists.txt のあるフォルダ。空ならお手本
    std::string plugin[2][2];
    // 実機プログラムのとき、どの版を載せるか。[チーム][0 = アタッカー機, 1 = ディフェンス機]
    struct Pick {
        std::string ref;     // git の名前（ブランチ名かコミット番号）。空なら開発中のフォルダのいまのファイル
        std::string label;   // 画面に出す名前
        std::string commit;  // ビルドした版のコミット番号。空なら開発中のフォルダのいまのファイル
        std::string path;    // 差し込んだ頭脳の版のとき: build/brain_versions/ に取り出した頭脳の場所
    };
    Pick pick[2][2];
    // 差し込んだ頭脳のとき、どの版を載せるか（ref が空なら、選んだフォルダのいまのファイル）。並びは plugin と同じ
    Pick brainPick[2][2];
    // 差し込んだ頭脳として実際に読み込む場所（版を選んでいれば、取り出したもの）
    const std::string& pluginPath(int team, int role) const {
        const Pick& p = brainPick[team][role];
        return p.ref.empty() || p.path.empty() ? plugin[team][role] : p.path;
    }
    // チームの設定ファイル（空なら使っていない）と、そこに書いてあった名前・機体ごとの形
    std::string teamFile[2];
    std::string teamTitle[2];
    std::string brainDir[2];  // 「run: コマンド」の頭脳を動かすフォルダ（読み込んだ設定ファイルのフォルダ。使うのをやめても変えない）
    RobotSetup robot[2][2];
    AirSetup airSetup[2];     // 配る版で AIR を選んでいる間だけ使う、選ぶ前の形と速さ
    TeamBrain teamBrain(int team) const {
        TeamBrain b(brain[team]);
        for (int r = 0; r < 2; r++) {
            b.commit[r] = pick[team][r].commit;
            b.plugin[r] = pluginPath(team, r);
            b.robot[r] = robot[team][r];
        }
        b.name = teamTitle[team];
        b.double_attacker = doubleAttacker[team];
        b.dir = brainDir[team];
        return b;
    }
    // 「機体の設定変更」の窓
    bool versionsOpen = false;
    bool seriesOpen = false;  // 「連続対戦」の窓
    int shapeFor = -1;        // 形を編集しているチーム（-1 = 編集の窓は閉じている）
    int shapeRole = 0;        // 編集している機体（0 = アタッカー, 1 = ディフェンス）
    bool shapePending = false;  // 車輪かラインセンサーを変えたので、つまみを離したら最初からやり直す
    double shapeSavedAt = -1e9;  // 保存した時刻（GetTime()）
    double exportedAt[2] = {-1e9, -1e9};  // チームの設定を書き出した時刻（GetTime()）
    bool doubleAttacker[2] = {false, false};  // ダブルアタッカー（ディフェンスの機体もアタッカーの頭脳で動かす）
    int listFor = -1;      // 版の一覧を開いている欄（チーム * 2 + 機体）。-1 = 閉じている
    int listScroll = 0;
    int seriesMatches = 10;     // 連続対戦の試合数
    double seriesMinutes = 2;   // 連続対戦の 1 試合の長さ [分]

    bool* slotsOn() { return practice ? practiceOn : matchOn; }

    // このフレームで押されたボタン
    bool rebuild = false;   // モードや練習相手を切り替えたので世界を作り直す
    bool kickoff = false;
    bool stepMode = false;  // コマ送りモード（止めたまま、→ キーで 1 コマずつ進める）
    double stepAmount = 0;  // このフレームで進めるコマ送りの時間 [s]
    bool neutralBall = false;
    bool clearTrail = false;
    int toggleOut = -1;     // 退場 / 復帰 を押されたロボットの番号
    int toggleSlot = -1;    // 有効のスイッチを押された機体（A0, D0, A1, D1 = 0〜3）
    bool enterAtHome = false;  // スイッチで入れた機体を、キックオフの位置から入れる（false = 空いた中立点から）
    double contactFriction = Params().robot_contact_friction;  // ロボット同士の接触の摩擦（下の帯のスライダー）
    int goalFor = -1;       // 手動の得点ボタンを押されたチーム
};

// 実機プログラムのビルド（開発中のフォルダの再ビルドや、ブランチ・コミットの版のビルド）。
// 時間がかかるので別のスレッドで動かし、その間も画面とシミュレーションは止めない
struct FirmwareBuild {
    std::thread worker;
    std::atomic<bool> running{false};
    std::atomic<bool> finished{false};  // 終わったが、まだ結果を画面に反映していない
    bool ok = false;
    std::string log;                    // コンパイラの出力（worker が書き、finished を見てから読む）
    std::function<void()> onDone;       // 成功したときに画面の側で行うこと（poll() から呼ぶ）
    std::vector<std::string> errors;    // 失敗したときに画面に出す行
    double shownAt = -1e9;              // 成功を知らせた時刻（GetTime()）

    // work を別のスレッドで動かす（成功したら true を返し、log に出力を入れる関数）
    void start(std::function<bool(std::string&)> work, std::function<void()> done = {}) {
        if (running) return;
        if (worker.joinable()) worker.join();
        errors.clear();
        onDone = std::move(done);
        running = true;
        worker = std::thread([this, work]() {
            log.clear();
            ok = work(log);
            finished = true;
            running = false;
        });
    }
    // 終わっていたら結果を受け取る。成功したら true（新しい版で最初からやり直す合図）
    bool poll() {
        if (!finished) return false;
        finished = false;
        worker.join();
        std::fputs(log.c_str(), stdout);  // 全文はターミナルに出す
        if (ok) {
            shownAt = GetTime();
            if (onDone) onDone();
            return true;
        }
        // 画面には「error」を含む行だけを、場所の長いパスを省いて出す
        size_t pos = 0;
        while (pos < log.size() && errors.size() < 8) {
            size_t end = log.find('\n', pos);
            if (end == std::string::npos) end = log.size();
            std::string line = log.substr(pos, end - pos);
            pos = end + 1;
            if (line.find("error") == std::string::npos) continue;
            size_t slash = line.rfind('/', line.find(':'));
            if (slash != std::string::npos) line = line.substr(slash + 1);
            errors.push_back(clip(line, 110));
            ensureGlyphs(errors.back());
        }
        if (errors.empty()) errors.push_back(L("ビルドに失敗しました（詳しくはターミナル）", "Build failed (see terminal)"));
        return false;
    }
    ~FirmwareBuild() {
        if (worker.joinable()) worker.join();
    }
};
FirmwareBuild gFwBuild;

// シミュレーター自身の更新（右の欄の「更新」ボタン）。git clone で入れたときだけ使える。
// 起動したら新しい版があるかを調べ、あれば 1 回押すだけで 取り込み → 作り直し → 開き直し まで進む
struct SelfUpdate {
    enum State { Idle, Checking, Latest, Available, Updating, Ready, Failed };
    std::atomic<int> state{Idle};
    std::atomic<int> behind{0};
    std::atomic<bool> rebuildOnly{false};  // 取り込みは済んでいて、作り直すだけでよい
    std::mutex mu;
    std::string message;  // 調べられなかった・更新できなかった理由（1 行）
    std::thread worker;

    void fail(const std::string& why, const std::string& log = "") {
        if (!log.empty()) std::fputs(log.c_str(), stderr);  // 詳しいことはターミナルに出す
        std::lock_guard<std::mutex> lock(mu);
        message = why;
        state = Failed;
    }
    std::string reason() {
        std::lock_guard<std::mutex> lock(mu);
        return message;
    }
    void run(std::function<void()> job) {
        if (worker.joinable()) worker.join();
        worker = std::thread(std::move(job));
    }
    void check() {
        state = Checking;
        run([this] {
            UpdateCheck c = checkForUpdate(simulatorRepo());
            if (!c.ok) return fail(c.error);
            behind = c.behind;
            rebuildOnly = c.needsBuild && c.behind == 0;  // 前の更新で取り込みまで済んでいる（つながらなくても作り直せる）
            if (!c.ok && !c.needsBuild) return fail(c.error);
            state = c.behind > 0 || c.needsBuild ? Available : Latest;
        });
    }
    void update() {
        state = Updating;
        run([this] {
            std::string log;
            if (!rebuildOnly && !pullUpdate(simulatorRepo(), log)) {
                // 理由は log の最後の行（こちらで書いた説明）
                std::string last = log;
                while (!last.empty() && last.back() == '\n') last.pop_back();
                return fail(last.substr(last.rfind('\n') == std::string::npos ? 0 : last.rfind('\n') + 1), log);
            }
            if (!buildSimulator(log)) return fail("新しい版を取り込んだが、作り直しに失敗した（理由はターミナル）。版の横の確認ボタンでやり直せる", log);
            state = Ready;
        });
    }
    ~SelfUpdate() {
        if (worker.joinable()) worker.join();
    }
};
SelfUpdate gUpdate;

AirRole roleOf(int r) { return r == 0 ? AirRole::Attack : AirRole::Defence; }

// その機体の AIR の実機プログラムのプロジェクトがあるか（src/main.cpp のあるフォルダを選んであるか）
bool airPresent(AirRole role) {
    std::error_code ec;
    return std::filesystem::exists(std::filesystem::path(airFirmwareSourceDir(role)) / "src" / "main.cpp", ec);
}
// どちらか 1 台ぶんでもあるか（無ければ、再ビルドで AIR の実機プログラムは作らない）
bool airPresent() { return airPresent(AirRole::Attack) || airPresent(AirRole::Defence); }

// 頭脳の切り替え: お手本 → AIR（AIR の実機プログラム）→ 差し込み → お手本。
// AIR のプログラムがまだ無い PC でも AIR は選べる（「機体の設定変更」に AIR フォルダの欄が出て、そこで選ぶ。それまではお手本で動く）
// AIR の部品が無いビルド（配布版など）では、組み立て済みの AIR（対戦用）が入っているときだけ AIR を選べる
void useAirSetup(Ui& ui, int team);
void cycleBrain(Ui& ui, int team) {
    Brain& b = ui.brain[team];
    b = b == Brain::Sample ? (airFirmwareSupported() || airUsable() ? Brain::Air : Brain::Plugin) : b == Brain::Air ? Brain::Plugin : Brain::Sample;
    useAirSetup(ui, team);
    ui.rebuild = true;
}

// 配る版: AIR（対戦用）を選んでいる間は、形と速さを AIR のもの（opponents/air/air.team）にする。
// 開発用のビルドでは、設定ファイル（examples/teams/air.team）を自分で選ぶので何もしない
void useAirSetup(Ui& ui, int team) {
    if (airFirmwareSupported()) return;
    if (ui.brain[team] == Brain::Air) enterAir(ui, team, airOpponentTeam("", airOpponentDir()));
    else leaveAir(ui, team);
}

const char* brainLabel(const Ui& ui, int team) {
    Brain b = ui.brain[team];
    if (team == 0) return b == Brain::Air ? L("青: AIR", "Blue: AIR") : b == Brain::Plugin ? L("青: 差し込み", "Blue: plug-in") : L("青: お手本", "Blue: sample");
    return b == Brain::Air ? L("黄: AIR", "Yel: AIR") : b == Brain::Plugin ? L("黄: 差し込み", "Yel: plug-in") : L("黄: お手本", "Yel: sample");
}

// 差し込んだ頭脳の短い名前（フォルダ名かファイル名）
std::string pluginTag(const std::string& path) {
    if (path.rfind("run:", 0) == 0) return path.substr(4);  // 別のプログラム: コマンドそのもの
    std::filesystem::path p(path);
    while (!p.empty() && p.filename().empty()) p = p.parent_path();  // 末尾の / を除く
    return isBrainProject(path) ? p.filename().string() : p.stem().string();
}

// 開発中のフォルダのいまのファイルを作り直し、ブランチを選んでいる欄はその先頭の版を取り出し直す。
// 差し込んだ頭脳のフォルダも作り直す
void startRebuild(Ui& ui) {
    struct Job { int team, role; std::string ref, commit; };
    auto jobs = std::make_shared<std::vector<Job>>();
    for (int t = 0; t < 2; t++)
        for (int r = 0; r < 2; r++)
            if (!ui.pick[t][r].ref.empty() && airFirmwareSupported()) jobs->push_back({t, r, ui.pick[t][r].ref, ""});
    // 差し込んだ頭脳: 版を選んでいる欄は取り出し直してビルド、それ以外はフォルダを作り直す
    struct BrainJob { int team, role; std::string src, ref, commit, path; };
    auto brainJobs = std::make_shared<std::vector<BrainJob>>();
    auto projects = std::make_shared<std::vector<std::string>>();
    for (int t = 0; t < 2; t++)
        for (int r = 0; r < 2; r++) {
            if (!ui.brainPick[t][r].ref.empty()) brainJobs->push_back({t, r, ui.plugin[t][r], ui.brainPick[t][r].ref, "", ""});
            else if (isBrainProject(ui.plugin[t][r]) &&
                     std::find(projects->begin(), projects->end(), ui.plugin[t][r]) == projects->end())
                projects->push_back(ui.plugin[t][r]);
        }
    const bool air = airPresent();
    gFwBuild.start(
        [jobs, brainJobs, projects, air](std::string& log) {
            bool ok = true;
            for (const std::string& dir : *projects) {
                std::string l;
                ok = buildBrainProject(dir, l) && ok;
                log += l;
            }
            for (BrainJob& j : *brainJobs) {
                std::string l;
                ok = buildBrainVersion(j.src, j.ref, j.commit, j.path, l) && ok;
                log += l;
            }
            if (!air) return ok;
            std::string l;
            ok = rebuildAirFirmware(l) && ok;
            log += l;
            for (Job& j : *jobs) {
                std::string l;
                ok = buildAirVersion(roleOf(j.role), j.ref, j.commit, l) && ok;
                log += l;
            }
            return ok;
        },
        [jobs, brainJobs, &ui]() {
            for (const Job& j : *jobs) ui.pick[j.team][j.role].commit = j.commit;
            for (const BrainJob& j : *brainJobs) {
                ui.brainPick[j.team][j.role].commit = j.commit;
                ui.brainPick[j.team][j.role].path = j.path;
            }
        });
}

// 1 つの欄の版を変える。いまのファイル（ref が空）ならすぐ、それ以外はビルドしてから切り替える
void choosePick(Ui& ui, int team, int role, const AirVersion* v) {
    if (!v) {
        ui.pick[team][role] = {};
        ui.brain[team] = Brain::Air;
        ui.rebuild = true;
        return;
    }
    if (!airFirmwareSupported()) {  // 配る版: 組み立て済みの版から選ぶだけ（入っていない版は選べない）
        for (const AirVersion& a : listAirOpponents(roleOf(role)))
            if (a.ref == v->ref) ui.pick[team][role] = {a.ref, a.label, a.ref, ""};
        ui.brain[team] = Brain::Air;
        useAirSetup(ui, team);
        ui.rebuild = true;
        return;
    }
    auto commit = std::make_shared<std::string>();
    Ui::Pick p{v->ref, v->label, ""};
    gFwBuild.start([role, p, commit](std::string& log) { return buildAirVersion(roleOf(role), p.ref, *commit, log); },
                   [&ui, team, role, p, commit]() {
                       ui.pick[team][role] = p;
                       ui.pick[team][role].commit = *commit;
                       ui.brain[team] = Brain::Air;
                   });
}


// 差し込む頭脳を変える。CMakeLists.txt のあるフォルダならビルドしてから、ファイルならすぐ切り替える
void choosePlugin(Ui& ui, int team, int role, const std::string& path) {
    // CMakeLists.txt の無いフォルダは差し込めない（前の頭脳のまま）
    std::error_code ec;
    if (std::filesystem::is_directory(path, ec) && !isBrainProject(path)) {
        if (std::filesystem::exists(std::filesystem::path(path) / "platformio.ini", ec))
            gFwBuild.errors = {L("PlatformIO のプロジェクトは、そのままでは差し込めません（CMakeLists.txt がありません）",
                                 "A PlatformIO project cannot be plugged in as is (no CMakeLists.txt)"),
                               L("AIR の基板なら「AIR フォルダ」の欄で選びます。ほかはつなぎ役のフォルダを作って選びます（docs/firmware-bridge.md）",
                                 "AIR boards go in the AIR folder row; otherwise make a bridge folder (docs/firmware-bridge.md)")};
        else
            gFwBuild.errors = {L("このフォルダには CMakeLists.txt がありません（作り方は docs/brain-plugin.md）",
                                 "No CMakeLists.txt in this folder (see docs/brain-plugin.md)")};
        return;
    }
    auto set = [&ui, team, role, path]() {
        // 試しに 1 台作ってみて、読み込めなければ理由を出す（そのときはお手本で動く）
        std::string err;
        const RobotSetup& rs = ui.robot[team][role];
        if (!makePluginBrain(path, team, role == 1, rs.custom_shape ? rs.shape : World().defaultShape(), &err)) {
            gFwBuild.errors = {L("頭脳を読み込めませんでした（rcj_setup と rcj_loop を公開しているか確かめてください）",
                                 "Could not load the brain (does it export rcj_setup and rcj_loop?)"),
                               clip(err, 110)};
            for (const std::string& e : gFwBuild.errors) ensureGlyphs(e);
        }
        ui.plugin[team][role] = path;
        ui.brainPick[team][role] = {};
        ui.brain[team] = Brain::Plugin;
        ui.rebuild = true;
    };
    if (!isBrainProject(path)) return set();
    gFwBuild.start([path](std::string& log) { return buildBrainProject(path, log); }, set);
}

// 差し込んだ頭脳の版を変える。いまのファイル（v が無い）ならすぐ、それ以外は取り出してビルドしてから切り替える
void chooseBrainPick(Ui& ui, int team, int role, const GitVersion* v) {
    if (!v) {
        ui.brainPick[team][role] = {};
        ui.rebuild = true;
        return;
    }
    struct Result { std::string commit, path; };
    auto res = std::make_shared<Result>();
    const std::string src = ui.plugin[team][role];
    Ui::Pick p{v->ref, v->label, "", ""};
    gFwBuild.start([src, p, res](std::string& log) { return buildBrainVersion(src, p.ref, res->commit, res->path, log); },
                   [&ui, team, role, p, res]() {
                       ui.brainPick[team][role] = p;
                       ui.brainPick[team][role].commit = res->commit;
                       ui.brainPick[team][role].path = res->path;
                       ui.brain[team] = Brain::Plugin;
                       ui.rebuild = true;
                   });
}

// 画面で選んだチームの設定ファイルを local.ini に書いておく（次に起動したときも使う。git には入れない）
std::string localIniPath() { return std::string(RCJ_SOURCE_DIR) + "/local.ini"; }
bool gSaveLocal = true;  // 起動時に --team / --sample を指定したときは、画面で選んだものを書かない（いつもの設定を残す）
// local.ini の中身。まだ読み込めていないチームの選択も持っておく（片方を保存したときに、もう片方を消さないように）。
// uiScale は画面の大きさの倍率（0 = 書いていない。Windows の表示の倍率に合わせる）
LocalSettings gLocal;

void saveLocalSettings() {
    if (gSaveLocal) gLocal.write(localIniPath());
}

// チームの設定ファイルを読み込み、頭脳・形・速さをそのチームに反映する。差し込む頭脳がフォルダならビルドもする
bool loadTeam(Ui& ui, int t, const std::string& path) {
    TeamBrain tb;
    std::string err;
    if (!loadTeamFile(path, tb, err)) {
        gFwBuild.errors = {L("チームの設定ファイルを読めませんでした", "Could not read the team file"), clip(err, 110)};
        for (const std::string& e : gFwBuild.errors) ensureGlyphs(e);
        return false;
    }
    ui.teamFile[t] = path;
    ui.teamTitle[t] = tb.name;
    ui.brainDir[t] = tb.dir;
    ui.doubleAttacker[t] = tb.double_attacker;
    ensureGlyphs(tb.name);
    // AIR の実機プログラム（brain = air）が無い PC でも AIR にする（AIR フォルダの欄が出て選べる。それまではお手本で動く）
    ui.brain[t] = tb.kind == Brain::Air && !airFirmwareSupported() && !airUsable() ? Brain::Sample : tb.kind;
    for (int r = 0; r < 2; r++) {
        ui.plugin[t][r] = tb.plugin[r];
        ui.pick[t][r] = {};
        ui.brainPick[t][r] = {};
        if (!airFirmwareSupported() && !tb.commit[r].empty())  // 配る版: 「air@2026-07」のように書いた版
            ui.pick[t][r] = {tb.commit[r], airOpponentLabel(tb.commit[r]), tb.commit[r], ""};
    }
    // 速さのスライダーも、設定ファイルの値（書いていなければ既定の値）にする
    ui.airSetup[t] = {};
    setRobots(ui, t, tb.robot);
    ui.rebuild = true;
    gLocal.teamFile[t] = path;
    saveLocalSettings();
    auto projects = std::make_shared<std::vector<std::string>>();
    for (int r = 0; r < 2; r++)
        if (isBrainProject(tb.plugin[r]) && (r == 0 || tb.plugin[1] != tb.plugin[0])) projects->push_back(tb.plugin[r]);
    if (!projects->empty()) {
        gFwBuild.start([projects](std::string& log) {
            bool ok = true;
            for (const std::string& dir : *projects) {
                std::string l;
                ok = buildBrainProject(dir, l) && ok;
                log += l;
            }
            return ok;
        });
    }
    return true;
}

// いまのチームの設定（頭脳・形・速さ）を、path の設定ファイルに書く。書けなければ理由を画面に出して false
// all: 前からあるファイルでも、中身を全部置き換える（書き出す）。false でも、使っているファイルと違う場所なら全部を書く
bool writeTeam(Ui& ui, int t, const std::string& path, bool all = false) {
    if (isBundledExample(path, simulatorRepo())) {
        gFwBuild.errors = {L("お手本のファイルには上書きできません（更新できなくなるため）。別の名前で保存してください",
                             "Bundled examples cannot be overwritten; save under another name")};
        return false;
    }
    TeamBrain tb = ui.teamBrain(t);
    for (int k = 0; k < 2; k++) tb.plugin[k] = ui.plugin[t][k];  // 版を選んでいても、書くのは元の場所
    for (int k = 0; k < 2; k++) {  // 速さは、いまのスライダーの値
        tb.robot[k].max_wheel_speed = ui.robotSpeed[t * 2 + k];
        tb.robot[k].max_accel = ui.robotAccel[t * 2 + k];
        tb.robot[k].kick_speed = ui.robotKick[t * 2 + k];
    }
    std::string err;
    if (all ? exportTeamFile(path, tb, err) : saveTeamAs(path, ui.teamFile[t], tb, err)) return true;
    gFwBuild.errors = {L("保存できませんでした", "Could not save"), clip(err, 110)};
    for (const std::string& e : gFwBuild.errors) ensureGlyphs(e);
    return false;
}

// チームの設定を保存する場所を選ぶ画面。名前に .team が無ければ足す。やめたときや、足した名前のファイルがもうあるときは空
std::string chooseTeamSave(const char* prompt, const std::string& dir, const std::string& name) {
    std::string err;
    const std::string path = teamSavePath(chooseSaveFile(prompt, dir, name), err);
    if (!err.empty()) {
        gFwBuild.errors = {L("保存しませんでした。別の名前にするか、名前の終わりに .team を付けて選び直してください",
                             "Not saved: use another name, or type the name with .team"), clip(err, 110)};
        for (const std::string& e : gFwBuild.errors) ensureGlyphs(e);
    }
    return path;
}

// チームの設定ファイルを使うのをやめる（形と速さは既定に戻す。頭脳はそのまま）
void clearTeam(Ui& ui, int t) {
    ui.teamFile[t].clear();
    ui.teamTitle[t].clear();
    ui.doubleAttacker[t] = false;
    const RobotSetup none[2];
    ui.airSetup[t] = {};
    setRobots(ui, t, none);
    useAirSetup(ui, t);
    ui.rebuild = true;
    gLocal.teamFile[t].clear();
    saveLocalSettings();
}

// 実機プログラムのフォルダを変えて作り直す。前のフォルダの版を選んでいた欄は、いまのファイルに戻す
void changeFolder(Ui& ui, AirRole role, const std::string& dir) {
    std::string err;
    if (!setAirFirmwareSourceDir(role, dir, err)) {
        if (err.rfind("missing:", 0) == 0)
            gFwBuild.errors = {L("このフォルダは動かせません。つなげるのは AIR の 2026 年版（AIR_MAIN_DCX / RE）か 2025 年版と同じ基板・部品のプログラムだけです",
                                 "This folder cannot run: only AIR 2026 (AIR_MAIN_DCX / RE) or 2025 board programs are supported"),
                               L("（足りない部品）", "(missing)") + err.substr(8),
                               L("フォルダは前のままです", "The folder was not changed")};
        else
            gFwBuild.errors = {L("このフォルダには src/main.cpp がありません", "No src/main.cpp in this folder"), err};
        for (const std::string& e : gFwBuild.errors) ensureGlyphs(e);
        return;
    }
    int r = role == AirRole::Attack ? 0 : 1;
    for (int t = 0; t < 2; t++) ui.pick[t][r] = {};
    startRebuild(ui);
}

// 失敗したときのエラーを、フィールドの左下に出す
void drawBuildErrors() {
    if (gFwBuild.errors.empty() || gFwBuild.running) return;
    const float size = 14, lineH = 18;
    float boxH = 30 + lineH * gFwBuild.errors.size();
    float y = gWinH - kStripH - boxH - 8;
    DrawRectangleRounded({10, y, (float)(gWinW - kPanelW - 20), boxH}, 0.1f, 6, Fade(BLACK, 0.82f));
    text(L("頭脳を用意できませんでした（ビルドの失敗なら、いまは前の版のまま動いています）", "Could not prepare the brain (on a build failure, the previous build keeps running)"),
         20, y + 6, 16, RED);
    for (size_t i = 0; i < gFwBuild.errors.size(); i++) text(gFwBuild.errors[i].c_str(), 20, y + 28 + lineH * i, size, RAYWHITE);
}

// Ui の設定を世界へ反映する（世界を作り直したあとにも呼ぶ）
void applySettings(World& w, const Ui& ui) {
    for (Robot& r : w.robots) {
        int slot = speedSlot(r.label);
        if (slot < 0) continue;
        r.max_wheel_speed = ui.robotSpeed[slot];
        r.max_accel = ui.robotAccel[slot];
        r.max_brake = ui.robot[slot / 2][slot % 2].max_brake;  // ブレーキは設定ファイルだけで決める（0 = 加速と同じ）
        r.kick_speed = ui.robotKick[slot];
        r.delay = ui.robot[slot / 2][slot % 2].delay;
        r.cam_delay = ui.robot[slot / 2][slot % 2].cam_delay;  // カメラの遅れも設定ファイルだけで決める
        r.dribble_accel = ui.robot[slot / 2][slot % 2].dribble_accel;  // ドリブラーの力の上限も同じ
        r.front_cam_fov = ui.robot[slot / 2][slot % 2].front_cam_fov;  // カメラの視野角も機体ごと（0 = 既定）
        r.back_cam_fov = ui.robot[slot / 2][slot % 2].back_cam_fov;
        // 形も、画面で編集したものをその場で反映する（並びは A0, D0, A1, D1）
        const RobotSetup& rs = ui.robot[slot / 2][slot % 2];
        r.shape = rs.custom_shape ? rs.shape : w.defaultShape();
    }
    w.p.ball_friction = ui.ballFriction;
    w.ball_frictionless = ui.frictionless;
    w.p.robot_contact_friction = ui.contactFriction;
    w.p.omni_dist200_m = ui.omniDist200;
    w.p.auto_return_time = ui.practice && ui.autoReturn ? 3.0 : 0.0;
    if (ui.practice) {
        w.ball_fixed = ui.ballFixed;
    } else {
        // 自動審判を切ると、場外・Lack of Progress・得点のすべてを人がボタンで決める
        w.p.out_of_bounds_rule = ui.autoReferee;
        w.p.pushing_rule = ui.autoReferee;
        w.p.multiple_defense_rule = ui.autoReferee;
        w.p.multiple_defense_call_time = ui.multipleDefenseTime;
        w.p.auto_lack_of_progress = ui.autoReferee;
        w.p.goal_kickoff = ui.autoReferee;
        w.p.goal_recenter = false;
        w.ball_fixed = false;
    }
}

// jitter が false なら、キックオフのボールは真ん中（画面で見るとき）。連続対戦では少しずらして毎回の展開を変える
void buildWorld(World& w, const Ui& ui, unsigned seed, bool jitter = false) {
    w = World(seed);
    if (!jitter) w.p.kickoff_ball_jitter = 0;
    const bool* on = ui.practice ? ui.practiceOn : ui.matchOn;
    setupSlots(w, on, ui.practice, ui.teamBrain(0), ui.teamBrain(1));
    applySettings(w, ui);
}

// 連続対戦。A = いまの青の組み合わせ、B = いまの黄の組み合わせ。画面を出さずに何試合も動かす。
// 偶数番目の試合は A が青、奇数番目は色を入れ替えて A が黄（機体ごとの速さなどの設定も一緒に入れ替える）。
// 試合はいくつかのスレッドで同時に進める（実機プログラムはロボットごとに別々に読み込むので混ざらない）
struct MatchSeries {
    struct Result {
        int index;
        bool aBlue;          // この試合で A が青だったか
        int aGoals, bGoals;
        int aOut, bOut;      // 場外の退場の回数
    };
    std::vector<std::thread> workers;
    std::atomic<bool> running{false}, cancel{false};
    std::atomic<int> next{0}, done{0};
    int total = 0;
    double seconds = 0;
    std::mutex mutex;
    std::vector<Result> results;  // 終わった順（mutex で守る）
    std::string aName, bName;     // 始めたときの組み合わせの名前

    void start(const Ui& base, int matches, double secs, std::string a, std::string b) {
        if (running) return;
        join();
        results.clear();
        total = matches;
        seconds = secs;
        aName = std::move(a);
        bName = std::move(b);
        next = done = 0;
        cancel = false;
        running = true;
        int n = std::clamp((int)std::thread::hardware_concurrency() - 1, 1, matches);
        for (int k = 0; k < n; k++) workers.emplace_back([this, base]() { work(base); });
    }
    void work(Ui u) {
        u.practice = false;
        u.autoReferee = true;  // 本番と同じく、場外・進展なし・プッシングなどを自動で判定する
        for (int i; (i = next++) < total && !cancel;) {
            Ui m = u;
            bool aBlue = i % 2 == 0;
            if (!aBlue) swapSides(m);  // 色を入れ替える
            World w(1000 + i);
            buildWorld(w, m, 1000 + i, true);
            while (w.time < seconds && !cancel) w.step(0.001);
            if (cancel) break;
            int out[2] = {0, 0};
            for (const Robot& r : w.robots) out[r.team] += r.penalties;
            int a = aBlue ? 0 : 1;
            std::lock_guard<std::mutex> lock(mutex);
            results.push_back({i, aBlue, w.score[a], w.score[1 - a], out[a], out[1 - a]});
            done++;
        }
        if (done >= total || cancel) running = false;
    }
    void join() {
        for (std::thread& t : workers)
            if (t.joinable()) t.join();
        workers.clear();
    }
    ~MatchSeries() {
        cancel = true;
        join();
    }
};
MatchSeries gSeries;

// 版の欄に出す短い名前（いまのファイルなら空）
std::string pickTag(const Ui::Pick& p) {
    if (p.ref.empty() || isAirOpponentVersion(p.ref)) return p.ref;
    return p.label.substr(0, p.label.find(' '));  // コミットなら「番号 日付 説明」の番号だけ
}
std::string pickTag(const Ui& ui, int team, int role) { return pickTag(ui.pick[team][role]); }

// チームの組み合わせの名前（連続対戦の結果に出す）
std::string teamName(const Ui& ui, int team) {
    if (!ui.teamTitle[team].empty()) return ui.teamTitle[team];
    if (ui.brain[team] == Brain::Plugin) {
        std::string n;
        for (int r = 0; r < 2; r++) {
            const std::string& p = ui.plugin[team][r];
            std::string tag = pickTag(ui.brainPick[team][r]);
            n += std::string(r == 0 ? "" : " / ") + (p.empty() ? L("お手本", "sample") : pluginTag(p) + (tag.empty() ? "" : "@" + tag));
        }
        return n;
    }
    if (ui.brain[team] != Brain::Air) return L("お手本", "sample");
    if (!airFirmwareSupported()) {
        std::string tag = pickTag(ui, team, 0);
        return tag.empty() ? "AIR" : "AIR@" + tag;
    }
    std::string n;
    for (int r = 0; r < 2; r++) {
        std::string tag = pickTag(ui, team, r);
        n += std::string(r == 0 ? "DCX " : " / RE ") + (tag.empty() ? L("いまのファイル", "working files") : tag);
    }
    return n;
}

void drawShapeEditor(Ui& ui, Rectangle box, int& sliding);

// 「機体の設定変更」と「連続対戦」の窓は、どちらか 1 つだけ開く
void toggleSetup(Ui& ui) {
    ui.versionsOpen = !ui.versionsOpen;
    ui.seriesOpen = false;
    ui.shapeFor = -1;
    ui.listFor = -1;
}
void toggleSeries(Ui& ui) {
    ui.seriesOpen = !ui.seriesOpen;
    ui.versionsOpen = false;
    ui.shapeFor = -1;
    ui.listFor = -1;
}

// 「機体の設定変更」の窓。フィールドの上に重ねて出す。sliding はつかんでいるスライダーの番号（形の編集で使う）
void drawVersions(Ui& ui, int& sliding) {
    if (!ui.versionsOpen) return;
    const float fieldW = gWinW - kPanelW, fieldH = gWinH - kStripH;
    const float bw = std::min(780.0f, fieldW - 30), bh = std::min(600.0f, fieldH - 20);
    const float bx = (fieldW - bw) / 2, by = (fieldH - bh) / 2, pad = 16;
    DrawRectangleRounded({bx, by, bw, bh}, 0.04f, 8, {30, 30, 36, 245});
    DrawRectangleRoundedLines({bx, by, bw, bh}, 0.04f, 8, {80, 80, 90, 255});
    if (ui.shapeFor >= 0) return drawShapeEditor(ui, {bx, by, bw, bh}, sliding);
    float x = bx + pad, y = by + 12;
    text(L("機体の設定変更", "Robot setup"), x, y, 20, RAYWHITE);
    if (button({bx + bw - pad - 90, y - 2, 90, 28}, L("閉じる [E]", "Close [E]"), false, 14)) {
        ui.versionsOpen = false;
        ui.listFor = -1;
    }
    {
        const Rectangle q = {bx + bw - pad - 90 - 8 - 28, y - 2, 28, 28};
        helpButton(ui.helpOpen, 7, q);
        std::vector<const char*> lines = {
            L("設定ファイルを選ぶ: 頭脳と形・性能をまとめた .team を使う（右クリック: やめる）", "Team file: use a .team (right-click: stop)"),
            L("形を編集: 直径・車輪・ラインセンサー・かき込み口・性能を変える", "Edit shape: size, wheels, sensors, pocket, performance"),
            L("書き出す: いまの設定を別の .team ファイルに保存する", "Export: save the current setup as a new .team"),
            L("ダブルアタッカー: 2 台ともアタッカーの頭脳で動かす", "Double attacker: both robots use the attacker brain"),
            L("青・黄のボタン: 頭脳を切り替える（お手本 → 差し込み など）", "Blue / Yellow: switch the brain"),
            L("差し込み: CMakeLists.txt のあるフォルダか共有ライブラリを選ぶ", "Plugin: a folder with CMakeLists.txt or a shared library"),
            L("▼: git のブランチ・コミットの版を選ぶ（元のフォルダは変わらない）", "v: pick a git branch / commit (the folder is not changed)"),
            L("Python など: .py などのプログラムを頭脳にする / 右クリック: お手本", "Python etc.: use a program as the brain / right-click: sample"),
            L("変えると、新しい設定で最初からやり直す", "Changes restart the match"),
        };
        floatHelp(ui.helpOpen, 7, q, lines);
    }
    y += 38;

    // 表: 列 = アタッカー / ディフェンス、行 = （AIR の）フォルダ / 青 / 黄
    const float labelW = 120, colW = (bw - 2 * pad - labelW - 10) / 2, rowH = 30, gap = 6;
    const bool busy = gFwBuild.running || gSeries.running;
    // AIR 用の表示（見出しの DCX / RE と AIR フォルダの欄）は、どちらかのチームの頭脳を AIR にしているときだけ出す
    // （配る版の AIR（対戦用）は組み立て済みで選び直せないので、出さない）
    const bool air = (ui.brain[0] == Brain::Air || ui.brain[1] == Brain::Air) && airFirmwareSupported();
    for (int r = 0; r < 2; r++)
        text(r == 0 ? (air ? L("アタッカー（AIR は DCX）", "Attacker (AIR: DCX)") : L("アタッカー", "Attacker"))
                    : (air ? L("ディフェンス（AIR は RE）", "Defender (AIR: RE)") : L("ディフェンス", "Defender")),
             x + labelW + r * (colW + 10), y, 15, LIGHTGRAY);
    y += 22;
    // AIR の実機プログラムのフォルダ: 左クリックで選び直す、右クリックでアップロード版に戻す。
    // まだ無い PC（reference/ が無いなど）でも、ここから選べる。片方だけでもよい
    if (air) {
        text(L("AIR フォルダ", "AIR folder"), x, y + 7, 15, LIGHTGRAY);
        for (int r = 0; r < 2; r++) {
            AirRole role = roleOf(r);
            std::string dir = airFirmwareSourceDir(role);
            bool isRef = dir == airFirmwareReferenceDir(role);
            bool refExists = std::filesystem::exists(std::filesystem::path(airFirmwareReferenceDir(role)) / "src" / "main.cpp");
            std::string name = !airPresent(role) ? L("（まだ選んでいない。クリックで選ぶ）", "(not set; click to choose)")
                                                 : dir.substr(dir.find_last_of('/') + 1) + (isRef ? L("（アップロード版）", " (uploaded)") : "");
            ensureGlyphs(name);
            Rectangle rc = {x + labelW + r * (colW + 10), y, colW, rowH};
            if (button(rc, name.c_str(), false, 14) && !busy) {
                // まだ選んでいなければ、rcj-sim の 1 つ上のフォルダから探し始める（無いフォルダを渡すと選ぶ画面が開かない）
                std::string start = airPresent(role) ? dir : std::filesystem::path(RCJ_SOURCE_DIR).parent_path().string();
                std::string picked = chooseFolder(r == 0 ? "アタッカー機の PlatformIO プロジェクト（main.cpp のある src の 1 つ上）"
                                                         : "ディフェンス機の PlatformIO プロジェクト（main.cpp のある src の 1 つ上）",
                                                  start);
                if (!picked.empty()) changeFolder(ui, role, picked);
            }
            if (CheckCollisionPointRec(GetMousePosition(), rc) && pressed(MOUSE_BUTTON_RIGHT) && !busy && !isRef && refExists)
                changeFolder(ui, role, airFirmwareReferenceDir(role));
        }
        y += rowH + 2;
        text(airPresent() ? L("クリック: フォルダを選ぶ / 右クリック: アップロード版に戻す", "Click: choose folder / Right-click: uploaded version")
                          : L("AIR_MAIN_DCX / RE などを選ぶと、ビルドして動かす（片方だけでもよい。選ぶまではお手本で動く）",
                              "Choose AIR_MAIN_DCX / RE etc. to build and run them (one is enough; sample until then)"),
             x + labelW, y, 13, GRAY);
        y += 22;
    }

    // チームの設定ファイル（頭脳とロボットの形をまとめて決める）。右クリックで使うのをやめる
    for (int t = 0; t < 2; t++) {
        text(t == 0 ? L("青の設定", "Blue file") : L("黄の設定", "Yel file"), x, y + 7, 15, kTeam[t]);
        const float editW = 100, exportW = 84, doubleW = 130;
        Rectangle rc = {x + labelW, y, 2 * colW + 10 - editW - exportW - doubleW - 18, rowH};
        const std::string& file = ui.teamFile[t];
        std::string label = file.empty() ? L("設定ファイルを選ぶ（なし）", "Choose a team file")
                                         : (ui.teamTitle[t].empty() ? "" : ui.teamTitle[t] + "  ") + "(" +
                                               std::filesystem::path(file).filename().string() + ")";
        ensureGlyphs(label);
        if (button(rc, clip(label, 34).c_str(), !file.empty(), 14) && !busy) {
            std::string start = file.empty() ? std::string(RCJ_SOURCE_DIR) + "/examples/teams" : std::filesystem::path(file).parent_path().string();
            std::string picked = chooseFolder("チームの設定ファイル（名前が .team で終わるファイル。お手本は rcj-sim の examples/teams）", start, true);
            if (!picked.empty() && std::filesystem::path(picked).extension() != ".team") {
                gFwBuild.errors = {L("選んだのはチームの設定ファイル（.team）ではありません", "That is not a team file (.team)"),
                                   L("持っていなければ、右の「形を編集」から「保存」で新しく作れます", "Create one with Edit shape > Save")};
            } else if (!picked.empty()) {
                loadTeam(ui, t, picked);
            }
        }
        if (CheckCollisionPointRec(GetMousePosition(), rc) && pressed(MOUSE_BUTTON_RIGHT) && !busy && !file.empty())
            clearTeam(ui, t);
        if (button({rc.x + rc.width + 6, y, editW, rowH}, L("形を編集", "Edit shape"), false, 14) && !busy) {
            ui.shapeFor = t;
            ui.shapeRole = 0;
            ui.listFor = -1;
        }
        // 書き出す: いまの頭脳・形・速さを、別の設定ファイルとして保存する（人に渡すときなど。使うファイルは変えない）
        const bool exported = GetTime() - ui.exportedAt[t] < 2.0;
        if (button({rc.x + rc.width + editW + 12, y, exportW, rowH}, exported ? L("書き出した", "Exported") : L("書き出す", "Export"),
                   exported, 14) && !busy) {
            std::string dir = file.empty() ? std::string(RCJ_SOURCE_DIR) + "/examples/teams" : std::filesystem::path(file).parent_path().string();
            std::string name = file.empty() ? "my_team.team" : std::filesystem::path(file).stem().string() + "_copy.team";
            std::string path = chooseTeamSave("チームの設定を書き出す", dir, name);
            if (!path.empty() && writeTeam(ui, t, path, true)) ui.exportedAt[t] = GetTime();
        }
        // ダブルアタッカー: ディフェンスの機体もアタッカーの頭脳で動かす（設定ファイルに保存すると double_attacker = yes）
        if (button({rc.x + rc.width + editW + exportW + 18, y, doubleW, rowH}, L("ダブルアタッカー", "Two attackers"),
                   ui.doubleAttacker[t], 13) && !busy) {
            ui.doubleAttacker[t] = !ui.doubleAttacker[t];
            ui.rebuild = true;
        }
        y += rowH + gap;
    }
    text(L("設定ファイル: 頭脳と形をまとめて決める（書き方は docs/team-file.md）/ 右クリック: 使うのをやめる / 書き出す: 別のファイルに保存",
           "Team file: brains and robot shapes (see docs/team-file.md) / Right-click: stop using / Export: save as a new file"),
         x + labelW, y - 2, 13, GRAY);
    y += 22;

    // チームごと: 頭脳（お手本 / 実機 / 差し込み）と、機体ごとの版か差し込む頭脳
    Rectangle listAnchor{};
    bool anyPlugin = false;
    for (int t = 0; t < 2; t++) {
        Brain kind = ui.brain[t];
        anyPlugin = anyPlugin || kind == Brain::Plugin;
        if (button({x, y, labelW - 10, rowH}, brainLabel(ui, t), kind != Brain::Sample, 14) && !busy) cycleBrain(ui, t);
        for (int r = 0; r < 2; r++) {
            Rectangle rc = {x + labelW + r * (colW + 10), y, colW, rowH};
            if (kind == Brain::Sample) {
                DrawRectangleRounded(rc, 0.25f, 6, {40, 40, 46, 255});
                text(L("（お手本の頭脳）", "(sample brain)"), rc.x + 10, rc.y + 8, 14, {110, 110, 118, 255});
            } else if (kind == Brain::Plugin) {
                // 左の広いボタン: CMakeLists.txt のあるフォルダを選ぶ、右の小さいボタン: できあがった共有ライブラリを選ぶ
                // 頭脳を選んでいれば、間に版のボタン（git のブランチ・コミットを選ぶ）
                const float fileW = 92;
                const std::string& cur = ui.plugin[t][r];
                const bool versioned = !cur.empty() && cur.rfind("run:", 0) != 0;
                const float verW = versioned ? 84 : 0;
                std::string label = cur.empty() ? L("C/C++ のフォルダ（いまはお手本）", "C/C++ folder (now sample)")
                                                : clip(pluginTag(cur), versioned ? 13 : 22);
                ensureGlyphs(label);
                std::string start = existingFolder(cur, std::string(RCJ_SOURCE_DIR) + "/examples");
                if (versioned) {
                    Rectangle verRc = {rc.x + rc.width - fileW - verW - 4, rc.y, verW, rc.height};
                    std::string tag = pickTag(ui.brainPick[t][r]);
                    std::string vl = (tag.empty() ? std::string(L("いま", "now")) : clip(tag, 8)) + " ▼";
                    ensureGlyphs(vl);
                    if (button(verRc, vl.c_str(), ui.listFor == t * 2 + r || !tag.empty(), 13) && !busy) {
                        ui.listFor = ui.listFor == t * 2 + r ? -1 : t * 2 + r;
                        ui.listScroll = 0;
                    }
                    if (ui.listFor == t * 2 + r) listAnchor = verRc;
                }
                if (button({rc.x, rc.y, rc.width - fileW - verW - (versioned ? 8 : 4), rc.height}, label.c_str(), !cur.empty(), 14) && !busy) {
                    std::string picked = chooseFolder("頭脳のフォルダ（CMakeLists.txt のあるところ）", start);
                    if (!picked.empty()) choosePlugin(ui, t, r, picked);
                }
                Rectangle fileRc = {rc.x + rc.width - fileW, rc.y, fileW, rc.height};
                if (button(fileRc, L("Python など", "Python etc."), false, 13) && !busy) {
                    std::string picked = chooseFolder("頭脳のファイル（共有ライブラリ .dylib / .so / .dll か、Python の .py）", start, true);
                    if (!picked.empty()) choosePlugin(ui, t, r, picked);
                }
                // 右クリックでお手本に戻す
                if (CheckCollisionPointRec(GetMousePosition(), rc) && pressed(MOUSE_BUTTON_RIGHT) && !busy && !cur.empty()) {
                    ui.plugin[t][r].clear();
                    ui.brainPick[t][r] = {};
                    ui.rebuild = true;
                }
            } else if (!airFirmwareSupported()) {
                // 配る版: 組み立て済みの AIR（対戦用）。いくつか入っていれば、版を選べる
                static const std::vector<AirVersion> versions[2] = {listAirOpponents(AirRole::Attack), listAirOpponents(AirRole::Defence)};
                const std::string& ref = ui.pick[t][r].ref;
                std::string label = versions[r].empty() ? "" : versions[r].front().label;
                for (const AirVersion& v : versions[r])
                    if (v.ref == ref) label = v.label;
                ensureGlyphs(label + "▼");
                if (versions[r].size() > 1) {
                    if (button(rc, ("AIR " + label + " ▼").c_str(), ui.listFor == t * 2 + r, 14) && !busy) {
                        ui.listFor = ui.listFor == t * 2 + r ? -1 : t * 2 + r;
                        ui.listScroll = 0;
                    }
                } else {
                    DrawRectangleRounded(rc, 0.25f, 6, {40, 40, 46, 255});
                    text(versions[r].empty() ? L("（お手本。この機体の AIR は入っていない）", "(sample; no AIR for this robot)")
                                             : ("AIR " + label).c_str(),
                         rc.x + 10, rc.y + 8, 14, LIGHTGRAY);
                }
            } else if (!airPresent(roleOf(r))) {
                // この機体の AIR の実機プログラムを選んでいない: お手本で動く
                DrawRectangleRounded(rc, 0.25f, 6, {40, 40, 46, 255});
                text(L("（お手本。上の AIR フォルダで選べる）", "(sample; choose in AIR folder)"), rc.x + 10, rc.y + 8, 14, {110, 110, 118, 255});
            } else {
                const Ui::Pick& p = ui.pick[t][r];
                std::string label = p.ref.empty() ? L("いまのファイル ▼", "Working files v") : clip(p.label, 26) + " ▼";
                ensureGlyphs(label);
                if (button(rc, label.c_str(), ui.listFor == t * 2 + r, 14) && !busy) {
                    ui.listFor = ui.listFor == t * 2 + r ? -1 : t * 2 + r;
                    ui.listScroll = 0;
                }
            }
            if (ui.listFor == t * 2 + r && kind == Brain::Air) listAnchor = rc;
        }
        y += rowH + gap;
    }
    if (anyPlugin) {
        text(L("C/C++: 頭脳かつなぎ役のフォルダ（CMakeLists.txt のあるところ）/ Python など: .py か共有ライブラリ / 右クリック: お手本",
               "Your team's brain or firmware bridge folder (with CMakeLists.txt) / Python etc.: .py or library / Right-click: sample"),
             x + labelW, y - 2, 13, GRAY);
        y += 18;
        text(L("▼: git のブランチ・コミットの版を選ぶ（取り出してビルドするので、元のフォルダは変わらない）",
               "v: pick a git branch / commit (extracted and built; your folder is untouched)"),
             x + labelW, y - 2, 13, GRAY);
        y += 18;
    }
    if (gFwBuild.running) text(L("ビルド中…（できたら最初からやり直します）", "Building... (restarts when done)"), x + labelW, y, 14, ORANGE);
    else if (!gFwBuild.errors.empty()) text(L("ビルドに失敗しました（左下を参照）", "Build failed (see bottom left)"), x + labelW, y, 14, RED);
    y += 26;

    // 版の一覧（いちばん上に重ねる）。ホイールで送る。外をクリックすると閉じる
    if (ui.listFor >= 0) {
        // 欄ごとに、どこの git の一覧か（AIR の実機プログラムか、差し込んだ頭脳の場所）
        static std::vector<GitVersion> items[4];
        static std::string fetchedFor[4];
        static double fetchedAt[4] = {-1e9, -1e9, -1e9, -1e9};
        int t = ui.listFor / 2, r = ui.listFor % 2, slot = ui.listFor;
        const bool plugin = ui.brain[t] == Brain::Plugin;
        const bool built = !plugin && !airFirmwareSupported();  // 組み立て済みの AIR（「いまのファイル」は無い）
        const std::string source = plugin ? ui.plugin[t][r] : built ? airOpponentDir() : std::string(airFirmwareSourceDir(roleOf(r)));
        if (GetTime() - fetchedAt[slot] > 5 || fetchedFor[slot] != source) {  // 開くたびに git から読み直す（5 秒以内なら前の結果）
            items[slot] = plugin ? listBrainVersions(source) : built ? listAirOpponents(roleOf(r)) : listAirVersions(roleOf(r));
            fetchedFor[slot] = source;
            fetchedAt[slot] = GetTime();
            std::string all;
            for (const GitVersion& v : items[slot]) all += v.label;
            ensureGlyphs(all);
        }
        const float itemH = 24;
        Rectangle box = {listAnchor.x, listAnchor.y + listAnchor.height + 2, std::max(listAnchor.width, 360.0f), 0};
        box.x = std::min(box.x, bx + bw - box.width - 4);
        int shown = std::max(3, (int)((by + bh - 8 - box.y) / itemH));
        const int head = built ? 0 : 1;  // 先頭に「いまのファイル」の行があるか
        int count = (int)items[slot].size() + head;
        const bool noGit = plugin && items[slot].empty();  // git で管理されていなければ、そう書いた行を 1 つ足す
        if (noGit) count++;
        shown = std::min(shown, count);
        box.height = shown * itemH + 4;
        ui.listScroll = std::clamp(ui.listScroll - (int)GetMouseWheelMove(), 0, std::max(0, count - shown));
        DrawRectangleRec(box, {22, 22, 26, 255});
        DrawRectangleLinesEx(box, 1, {90, 90, 100, 255});
        bool clicked = pressed(MOUSE_BUTTON_LEFT);
        for (int k = 0; k < shown; k++) {
            int i = ui.listScroll + k;
            Rectangle it = {box.x + 2, box.y + 2 + k * itemH, box.width - 4, itemH};
            bool hover = CheckCollisionPointRec(GetMousePosition(), it);
            if (hover) DrawRectangleRec(it, {60, 60, 72, 255});
            if (noGit && i == 1) {
                text(L("（git で管理されていないので、版は選べません）", "(not a git repository; no versions)"), it.x + 8, it.y + 4, 14, GRAY);
                continue;
            }
            const GitVersion* v = i < head ? nullptr : &items[slot][i - head];
            std::string label = v ? clip(v->label, 44) : L("いまのファイル（保存していない変更も含む）", "Working files (incl. uncommitted)");
            Color c = !v ? SKYBLUE : v->branch ? Color{240, 200, 120, 255} : RAYWHITE;
            text(v && v->branch ? TextFormat(L("ブランチ  %s", "branch  %s"), label.c_str()) : label.c_str(), it.x + 8, it.y + 4, 14, c);
            if (hover && clicked) {
                if (plugin) chooseBrainPick(ui, t, r, v);
                else choosePick(ui, t, r, v);
                ui.listFor = -1;
                clicked = false;
            }
        }
        if (clicked && !CheckCollisionPointRec(GetMousePosition(), box) && !CheckCollisionPointRec(GetMousePosition(), listAnchor))
            ui.listFor = -1;
    }
}

// 「連続対戦」の窓。フィールドの上に重ねて出す。A = いまの青の組み合わせ、B = いまの黄の組み合わせ
void drawSeries(Ui& ui) {
    if (!ui.seriesOpen) return;
    const float fieldW = gWinW - kPanelW, fieldH = gWinH - kStripH;
    const float bw = std::min(780.0f, fieldW - 30), bh = std::min(600.0f, fieldH - 20);
    const float bx = (fieldW - bw) / 2, by = (fieldH - bh) / 2, pad = 16, labelW = 120;
    DrawRectangleRounded({bx, by, bw, bh}, 0.04f, 8, {30, 30, 36, 245});
    DrawRectangleRoundedLines({bx, by, bw, bh}, 0.04f, 8, {80, 80, 90, 255});
    float x = bx + pad, y = by + 12;
    text(L("連続対戦", "Series"), x, y, 20, RAYWHITE);
    if (button({bx + bw - pad - 90, y - 2, 90, 28}, L("閉じる [S]", "Close [S]"), false, 14)) ui.seriesOpen = false;
    y += 44;
    const int counts[] = {2, 4, 10, 20, 50, 100};
    const double minutes[] = {0.5, 1, 2, 5, 10};
    auto stepIn = [](auto& v, const auto& opts, int n, int dir) {
        int i = 0;
        while (i < n - 1 && opts[i] < v) i++;
        v = opts[std::clamp(i + dir, 0, n - 1)];
    };
    float cx = x + labelW;
    if (button({cx, y, 26, 28}, "-") && !gSeries.running) stepIn(ui.seriesMatches, counts, 6, -1);
    text(TextFormat(L("%d 試合", "%d games"), ui.seriesMatches), cx + 34, y + 6, 15, RAYWHITE);
    if (button({cx + 100, y, 26, 28}, "+") && !gSeries.running) stepIn(ui.seriesMatches, counts, 6, 1);
    cx += 145;
    if (button({cx, y, 26, 28}, "-") && !gSeries.running) stepIn(ui.seriesMinutes, minutes, 5, -1);
    text(TextFormat(L("1 試合 %g 分", "%g min each"), ui.seriesMinutes), cx + 34, y + 6, 15, RAYWHITE);
    if (button({cx + 130, y, 26, 28}, "+") && !gSeries.running) stepIn(ui.seriesMinutes, minutes, 5, 1);
    cx += 175;
    if (gSeries.running) {
        if (button({cx, y, 90, 28}, L("中止", "Stop"), true, 14)) gSeries.cancel = true;
    } else if (button({cx, y, 90, 28}, L("開始", "Start"), false, 14) && !gFwBuild.running) {
        gSeries.start(ui, ui.seriesMatches, ui.seriesMinutes * 60, teamName(ui, 0), teamName(ui, 1));
        ensureGlyphs(gSeries.aName + gSeries.bName);
    }
    y += 36;
    text(L("A = いまの青の組み合わせ、B = いまの黄の組み合わせ。半分の試合は色を入れ替える。自動審判は入。",
           "A = current blue, B = current yellow. Colors swap every other game. Auto referee on."),
         x, y, 13, GRAY);
    y += 22;

    // 結果（A から見た勝ち負け）
    std::vector<MatchSeries::Result> res;
    {
        std::lock_guard<std::mutex> lock(gSeries.mutex);
        res = gSeries.results;
    }
    std::sort(res.begin(), res.end(), [](const auto& a, const auto& b) { return a.index < b.index; });
    if (gSeries.total > 0) {
        int win = 0, draw = 0, lose = 0, gf = 0, ga = 0, oa = 0, ob = 0;
        for (const auto& r : res) {
            win += r.aGoals > r.bGoals;
            draw += r.aGoals == r.bGoals;
            lose += r.aGoals < r.bGoals;
            gf += r.aGoals;
            ga += r.bGoals;
            oa += r.aOut;
            ob += r.bOut;
        }
        text(TextFormat("A: %s", gSeries.aName.c_str()), x, y, 14, kTeam[0]);
        y += 18;
        text(TextFormat("B: %s", gSeries.bName.c_str()), x, y, 14, kTeam[1]);
        y += 24;
        // 進み具合
        float barW = bw - 2 * pad;
        DrawRectangleRounded({x, y, barW, 8}, 1, 4, {60, 60, 70, 255});
        DrawRectangleRounded({x, y, barW * (float)res.size() / gSeries.total, 8}, 1, 4, {70, 110, 200, 255});
        y += 14;
        text(TextFormat(L("%d / %d 試合%s", "%d / %d games%s"), (int)res.size(), gSeries.total,
                        gSeries.running ? L("（実行中）", " (running)") : (int)res.size() < gSeries.total ? L("（中止）", " (stopped)") : ""),
             x, y, 14, LIGHTGRAY);
        y += 22;
        text(TextFormat(L("A の  %d 勝  %d 分  %d 敗    得点 %d - %d    退場 A %d 回 / B %d 回",
                          "A:  %d W  %d D  %d L    goals %d - %d    out A %d / B %d"),
                        win, draw, lose, gf, ga, oa, ob),
             x, y, 18, RAYWHITE);
        y += 30;
        // 1 試合ずつ（番号の大きい順）。入りきるぶんだけ
        for (int i = (int)res.size() - 1; i >= 0 && y < by + bh - 20; i--) {
            const auto& r = res[i];
            text(TextFormat(L("#%-3d A（%s） %d - %d B（%s）   退場 %d / %d", "#%-3d A(%s) %d - %d B(%s)   out %d / %d"), r.index + 1,
                            r.aBlue ? L("青", "blue") : L("黄", "yel"), r.aGoals, r.bGoals, r.aBlue ? L("黄", "yel") : L("青", "blue"),
                            r.aOut, r.bOut),
                 x, y, 14, r.aGoals > r.bGoals ? Color{140, 200, 140, 255} : r.aGoals < r.bGoals ? Color{220, 140, 140, 255} : LIGHTGRAY);
            y += 18;
        }
    }

}

// 版の名前（配る版は VERSION ファイルの名前、開発中は dev）
#ifndef RCJ_VERSION
#define RCJ_VERSION "dev"
#endif
const char* rcjVersionName() { return RCJ_VERSION; }

// スライダー 1 本。id はつかんでいるスライダーの区別に使う。描いた幅を返す
// base は基準値。つまみの通り道に白い目印を出し、右クリックでその値に戻す
// 数字を打ち込んでいるスライダーの番号（-1 = 打ち込んでいない）と、打ち込んだ文字。打ち込み中はキー操作を止める
int gTypingId = -1;
std::string gTyped;
bool gTypingDrawn = false;  // 打ち込んでいるスライダーを、このコマで描いたか（消えたら打ち込みを終える）

float slider(float x, float y, float h, const char* label, const char* fmt, double& value, double base, double lo, double hi,
             double step, int id, int& active, Color labelColor = LIGHTGRAY, Color fill = {70, 110, 200, 255}) {
    const float trackW = 84;
    text(label, x, y + 3, 14, labelColor);
    float labelW = MeasureTextEx(gFont, label, 14, gJapanese ? 0.0f : 1.4f).x + 8;
    Rectangle track = {x + labelW, y + h / 2 - 3, trackW, 6};
    Rectangle grab = {track.x - 8, y - 4, track.width + 16, h + 8};
    Vector2 m = GetMousePosition();
    if (pressed(MOUSE_BUTTON_LEFT) && CheckCollisionPointRec(m, grab)) active = id;
    if (pressed(MOUSE_BUTTON_RIGHT) && CheckCollisionPointRec(m, grab)) value = base;
    if (active == id) {
        double t = std::clamp((m.x - track.x) / track.width, 0.0f, 1.0f);
        value = std::round((lo + t * (hi - lo)) / step) * step;
    }
    float knob = track.x + (float)((value - lo) / (hi - lo)) * track.width;
    DrawRectangleRounded(track, 1, 4, {70, 70, 80, 255});
    DrawRectangleRounded({track.x, track.y, knob - track.x, track.height}, 1, 4, fill);
    float baseX = track.x + (float)((base - lo) / (hi - lo)) * track.width;
    DrawRectangleRec({baseX - 1, track.y - 6, 2, 18}, RAYWHITE);  // 基準値の目印
    DrawCircleV({knob, track.y + 3}, 7, active == id ? RAYWHITE : LIGHTGRAY);
    // 右の数字をクリックすると、キーボードで打ち込める（Enter で決める / Esc かほかをクリックでやめる）
    Rectangle numBox = {track.x + trackW + 9, y - 1, 46, h + 2};  // つまみをつかむ範囲（右へ 8）とは重ねない
    if (pressed(MOUSE_BUTTON_LEFT)) {
        if (CheckCollisionPointRec(m, numBox)) {
            gTypingId = id;
            gTyped.clear();
        } else if (gTypingId == id) {
            gTypingId = -1;
        }
    }
    if (gTypingId == id) {
        for (int c = GetCharPressed(); c > 0; c = GetCharPressed())
            if (char ch = numberChar(c); ch && gTyped.size() < 10) gTyped += ch;
        if (IsKeyPressed(KEY_BACKSPACE) && !gTyped.empty()) gTyped.pop_back();
        if (IsKeyPressed(KEY_ENTER) || IsKeyPressed(KEY_KP_ENTER)) {
            double v;
            if (parseNumber(gTyped, lo, hi, v)) value = v;
            gTypingId = -1;
        } else if (IsKeyPressed(KEY_ESCAPE)) {
            gTypingId = -1;
        }
    }
    if (gTypingId == id) {
        gTypingDrawn = true;
        DrawRectangleRec(numBox, {20, 20, 24, 255});
        DrawRectangleLinesEx(numBox, 1, {120, 160, 240, 255});
        bool caret = std::fmod(GetTime(), 1.0) < 0.5;
        text((gTyped + (caret ? "|" : "")).c_str(), numBox.x + 4, y + 2, 15, RAYWHITE);
    } else {
        text(TextFormat(fmt, value), track.x + trackW + 9, y + 2, 15, RAYWHITE);
    }
    return labelW + trackW + 50;
}


// ロボットを上から見た図（正面が上）。車輪は番号と、モーター値をプラスにしたときにロボットを押す向きの矢印つき
void drawShapePreview(const RobotShape& sh, int team, Rectangle area) {
    DrawRectangleRounded(area, 0.04f, 6, {22, 22, 26, 255});
    Vector2 c = {area.x + area.width / 2, area.y + area.height / 2 + 8};
    const float scale = (std::min(area.width, area.height) / 2 - 34) / 0.125f;  // 半径 12.5cm がちょうど入る
    auto at = [&](double deg, double r) {  // 正面 0・時計回りの角度と、中心からの距離 [m] → 画面の位置
        double a = deg2rad(deg);
        return Vector2{c.x + (float)(std::sin(a) * r * scale), c.y - (float)(std::cos(a) * r * scale)};
    };
    DrawCircleV(c, (float)sh.radius * scale, Fade(kTeam[team], 0.85f));
    DrawCircleLinesV(c, (float)sh.radius * scale, BLACK);
    drawPocket(sh, c, -90, scale, {22, 22, 26, 255});
    DrawLineEx(c, at(0, sh.radius - (sh.hasPocket() ? sh.pocket_depth : 0)), 3, BLACK);  // 正面
    text(L("前", "Front"), at(0, sh.radius).x - 8, at(0, sh.radius).y - 24, 15, RAYWHITE);
    for (int i = 0; i < sh.line_count; i++) DrawCircleV(at(360.0 * i / sh.line_count, sh.line_ring_radius), 2.5f, DARKGRAY);
    for (size_t i = 0; i < sh.wheel_angle_deg.size(); i++) {
        double a = sh.wheel_angle_deg[i];
        Vector2 p = at(a, sh.wheel_dist);
        // 車輪は外周に沿う向き（中心からの向きに直角）
        DrawRectanglePro({p.x, p.y, 26, 9}, {13, 4.5f}, (float)a, {40, 40, 40, 255});
        // プラスの向き: ロボットを時計回りに回す向き（画面では、正面 0 度の車輪なら右）
        double r = deg2rad(a);
        Vector2 dir = {(float)std::cos(r), (float)std::sin(r)};
        Vector2 tip = {p.x + dir.x * 24, p.y + dir.y * 24};
        DrawLineEx(p, tip, 2, ORANGE);
        Vector2 side = {-dir.y * 5, dir.x * 5};
        DrawTriangle(tip, {tip.x - dir.x * 8 - side.x, tip.y - dir.y * 8 - side.y}, {tip.x - dir.x * 8 + side.x, tip.y - dir.y * 8 + side.y}, ORANGE);
        Vector2 label = at(a, sh.wheel_dist + 0.03);
        text(TextFormat("%d", (int)i), label.x - 4, label.y - 8, 15, RAYWHITE);
    }
}

// 形の編集の窓（「機体の設定変更」の窓の中身を入れ替えて出す）。動かした値はその場でフィールドのロボットに反映する
void drawShapeEditor(Ui& ui, Rectangle box, int& sliding) {
    const int t = ui.shapeFor, r = ui.shapeRole;
    const float pad = 16;
    float x = box.x + pad, y = box.y + 12;
    text(TextFormat(L("ロボットの形（%s）", "Robot shape (%s)"), t == 0 ? L("青", "blue") : L("黄", "yellow")), x, y, 20, kTeam[t]);
    if (button({box.x + box.width - pad - 90, y - 2, 90, 28}, L("戻る", "Back"), false, 14)) ui.shapeFor = -1;
    y += 38;
    for (int k = 0; k < 2; k++)
        if (button({x + k * 130, y, 122, 28}, k == 0 ? L("アタッカー", "Attacker") : L("ディフェンス", "Defender"), r == k, 14)) ui.shapeRole = k;
    y += 40;

    RobotSetup& rs = ui.robot[t][r];
    if (!rs.custom_shape) rs.shape = World().defaultShape();  // まだ編集していなければ既定の形から
    const RobotShape before = rs.shape;
    RobotShape& sh = rs.shape;
    const RobotShape base = World().defaultShape();

    const float previewW = std::min(260.0f, box.width * 0.34f);
    drawShapePreview(sh, t, {x, y, previewW, previewW});
    text(L("矢印 = モーター値をプラスに\nしたとき、その車輪がロボットを\n押す向き（全部プラスで右旋回）",
           "Arrow = where the wheel pushes\nthe robot for a plus motor value\n(all plus = turn right)"),
         x, y + previewW + 8, 13, GRAY);
    // かき込み口（ドリブラーが無くても、口に入ったボールは前へ進む間は一緒に運べる）と、床のグリップ
    {
        float ly = y + previewW + 60;
        const float h = 20, rowH = 30;
        double pw = sh.pocket_width * 100, pd = sh.pocket_depth * 100;
        slider(x, ly, h, L("口の幅 [cm]", "Pocket w [cm]"), "%.1f", pw, base.pocket_width * 100, 0, 10, 0.5, 120, sliding);
        slider(x, ly + rowH, h, L("口の深さ [cm]", "Pocket d [cm]"), "%.1f", pd, base.pocket_depth * 100, 0, 5, 0.25, 121, sliding);
        slider(x, ly + 2 * rowH, h, L("グリップ μ", "Grip mu"), "%.2f", sh.grip, base.grip, 0, 1.5, 0.05, 122, sliding);
        sh.pocket_width = pw / 100;
        sh.pocket_depth = std::min(pd / 100, sh.radius * 0.6);
        text(L("口: 幅か深さが 0 なら口なし / グリップ: 0 なら滑らない", "Pocket: 0 = none / Grip: 0 = never slips"), x, ly + 3 * rowH - 4, 13, GRAY);
    }

    // 値（cm などで見せて、m に直して入れる）
    float cx = x + previewW + 20, cy = y;
    const float h = 20, rowH = 30;
    double dia = sh.radius * 200, wheelCm = sh.wheel_dist * 100, ringCm = sh.line_ring_radius * 100, lines = sh.line_count;
    slider(cx, cy, h, L("直径 [cm]", "Diameter [cm]"), "%.1f", dia, base.radius * 200, 10, 25, 0.5, 100, sliding);
    slider(cx, cy + rowH, h, L("重さ [kg]", "Mass [kg]"), "%.2f", sh.mass, base.mass, 0.5, 2.5, 0.05, 101, sliding);
    slider(cx, cy + 2 * rowH, h, L("車輪まで [cm]", "Wheel dist [cm]"), "%.1f", wheelCm, base.wheel_dist * 100, 3, 12, 0.5, 102, sliding);
    slider(cx, cy + 3 * rowH, h, L("ライン数", "Line sensors"), "%.0f", lines, base.line_count, 0, 64, 1, 103, sliding);
    slider(cx, cy + 4 * rowH, h, L("リング半径 [cm]", "Ring radius [cm]"), "%.1f", ringCm, base.line_ring_radius * 100, 3, 11, 0.5, 104, sliding);
    sh.radius = dia / 200;
    sh.wheel_dist = wheelCm / 100;
    sh.line_ring_radius = ringCm / 100;
    sh.line_count = (int)std::lround(lines);

    // 性能（3 列目）: 下の帯のスライダーと同じ値。保存するとチームの設定ファイルに入る
    {
        const int slot = t * 2 + r;
        const Params bp;
        float px = cx + 250, py = cy;
        text(L("性能（m/s・m/s²・m/s・ms・度）", "Performance"), px, py + 2, 14, LIGHTGRAY);
        py += rowH;
        slider(px, py, h, L("最高速", "Speed"), "%.2f", ui.robotSpeed[slot], bp.max_wheel_speed, 0.4, 2 * bp.max_wheel_speed - 0.4, 0.05,
               130, sliding);
        slider(px, py + rowH, h, L("加速", "Accel"), "%.1f", ui.robotAccel[slot], bp.max_accel, 0.5, 2 * bp.max_accel - 0.5, 0.5, 131,
               sliding);
        slider(px, py + 2 * rowH, h, L("キック", "Kick"), "%.2f", ui.robotKick[slot], bp.kick_speed, 0.1, 2 * bp.kick_speed - 0.1, 0.05,
               132, sliding);
        double delayMs = rs.delay < 0 ? bp.brain_delay * 1000 : rs.delay * 1000;
        const double was = delayMs;
        slider(px, py + 3 * rowH, h, L("遅れ", "Delay"), "%.0f", delayMs, bp.brain_delay * 1000, 0, 200, 5, 133, sliding);
        if (delayMs != was) rs.delay = delayMs / 1000;
        // カメラの視野角（0 = 既定の値のまま。動かすとこの機体の値になる）。車輪の行（ボタンが右へ広がる）は空けて、その下に置く
        double front = rs.front_cam_fov > 0 ? rs.front_cam_fov : bp.front_cam_fov_deg;
        double back = rs.back_cam_fov > 0 ? rs.back_cam_fov : bp.back_cam_fov_deg;
        const double f0 = front, b0 = back;
        slider(px, py + 5 * rowH + 6, h, L("前カメラ視野", "Front FOV"), "%.0f", front, bp.front_cam_fov_deg, 20, 100, 5, 134, sliding);
        slider(px, py + 6 * rowH + 6, h, L("後ろカメラ視野", "Back FOV"), "%.0f", back, bp.back_cam_fov_deg, 40, 160, 5, 135, sliding);
        if (front != f0) rs.front_cam_fov = front;
        if (back != b0) rs.back_cam_fov = back;
    }
    cy += 5 * rowH + 6;

    // 車輪: 数と並び。数を変えると等間隔に並べ直す
    int n = (int)sh.wheel_angle_deg.size();
    text(L("車輪", "Wheels"), cx, cy + 6, 14, LIGHTGRAY);
    auto spread = [&](int count) {
        sh.wheel_angle_deg.clear();
        for (int i = 0; i < count; i++) sh.wheel_angle_deg.push_back(180.0 / count + 360.0 * i / count);
    };
    if (button({cx + 50, cy, 26, 26}, "-") && n > 2) spread(n - 1);
    text(TextFormat(L("%d 輪", "%d"), n), cx + 84, cy + 5, 15, RAYWHITE);
    if (button({cx + 120, cy, 26, 26}, "+") && n < 8) spread(n + 1);
    struct Preset { const char* label; std::vector<double> a; };
    const Preset presets[] = {{L("X 型", "X"), {45, 135, 225, 315}}, {L("+ 型", "+"), {0, 90, 180, 270}},
                              {L("3 輪", "3"), {60, 180, 300}}, {L("3 輪 前", "3 front"), {0, 120, 240}}};
    float px0 = cx + 160;
    for (const Preset& p : presets) {
        float w = MeasureTextEx(gFont, p.label, 13, gJapanese ? 0.0f : 1.3f).x + 16;
        if (button({px0, cy, w, 26}, p.label, sh.wheel_angle_deg == p.a, 13)) sh.wheel_angle_deg = p.a;
        px0 += w + 4;
    }
    cy += 34;
    for (int i = 0; i < (int)sh.wheel_angle_deg.size(); i++) {
        slider(cx, cy, h, TextFormat(L("車輪 %d [度]", "Wheel %d [deg]"), i), "%.0f", sh.wheel_angle_deg[i],
               i < (int)base.wheel_angle_deg.size() ? base.wheel_angle_deg[i] : 0, 0, 355, 5, 110 + i, sliding);
        cy += 26;
    }

    // 下のボタン
    float by = box.y + box.height - 44, bx = x;
    if (button({bx, by, 170, 30}, L("もう片方にも同じ形", "Copy to the other"), false, 14)) {
        ui.robot[t][1 - r].shape = sh;
        ui.robot[t][1 - r].custom_shape = true;
        ui.shapePending = true;
    }
    bx += 178;
    bool reset = button({bx, by, 130, 30}, L("既定の形に戻す", "Reset"), false, 14);
    bx += 138;
    if (button({bx, by, 110, 30}, L("保存", "Save"), GetTime() - ui.shapeSavedAt < 2.0, 14)) {
        std::string path = ui.teamFile[t];
        if (path.empty()) path = chooseTeamSave("チームの設定ファイルを保存", std::string(RCJ_SOURCE_DIR) + "/examples/teams", "my_team.team");
        else if (isBundledExample(path, simulatorRepo())) {  // お手本は書き換えず、写しを作ってそちらを使う
            const std::filesystem::path p(path);
            path = chooseTeamSave("お手本は書き換えずに、別の名前で保存", p.parent_path().string(), p.stem().string() + "_copy.team");
        }
        if (!path.empty() && writeTeam(ui, t, path)) {
            ui.shapeSavedAt = GetTime();
            if (ui.teamFile[t] != path) {
                ui.teamFile[t] = path;
                gLocal.teamFile[t] = path;
                saveLocalSettings();
            }
        }
    }
    const char* note = GetTime() - ui.shapeSavedAt < 3.0 ? L("保存しました", "Saved")
                       : ui.teamFile[t].empty() ? L("保存: 新しい設定ファイルを作る", "Save: create a new team file")
                                                : L("保存: 設定ファイルの形と速さの行を書き直す", "Save: rewrite shape lines in the team file");
    text(note, bx + 120, by + 7, 13, GetTime() - ui.shapeSavedAt < 3.0 ? Color{140, 200, 140, 255} : GRAY);

    // 変えたら、この機体は編集した形を使う。車輪とラインセンサーは頭脳に伝え直すので、つまみを離してからやり直す
    bool changed = sh.radius != before.radius || sh.mass != before.mass || sh.wheel_dist != before.wheel_dist ||
                   sh.line_ring_radius != before.line_ring_radius || sh.pocket_width != before.pocket_width ||
                   sh.pocket_depth != before.pocket_depth || sh.grip != before.grip;
    bool restart = sh.wheel_angle_deg != before.wheel_angle_deg || sh.line_count != before.line_count;
    if (changed || restart) rs.custom_shape = true;
    if (restart) ui.shapePending = true;
    if (reset) {
        rs.custom_shape = false;
        sh = base;
        ui.shapePending = true;
    }
    if (ui.shapePending && !IsMouseButtonDown(MOUSE_BUTTON_LEFT)) {
        ui.shapePending = false;
        ui.rebuild = true;
    }
}

// フィールドの下の帯（2 段）。
//   1 段目: ボールの減速・摩擦なしと、全方位カメラの距離の換算（AIR のみ）
//   2 段目: 機体ごと（A0, D0, A1, D1）のカメラの視野の強調表示と「？」
// active はつかんでいるスライダーの番号（0 = なし）。その間はフィールドのクリックとして扱わない
void drawSpeedStrip(const World& w, Ui& ui, int& active) {
    const float rowH = 25, h = 21;
    const float y1 = gWinH - kStripH + 5, y2 = y1 + rowH;
    if (!IsMouseButtonDown(MOUSE_BUTTON_LEFT)) active = 0;
    const Params base;  // 基準値。どのスライダーも基準値が真ん中に来る範囲にしてある

    float x = 12;
    x += slider(x, y1, h, L("ボール減速", "Ball decel"), "%.2f", ui.ballFriction, base.ball_friction, 0.0, 2 * base.ball_friction, 0.05, 1, active);
    // 摩擦なしモード（置いた・投げたボールが、ロボットに触れるまで減速しない）
    if (button({x - 8, y1 - 1, 112, h + 1}, ui.frictionless ? L("摩擦なし: 入 [B]", "No friction ON [B]") : L("摩擦なし: 切 [B]", "No friction OFF [B]"),
               ui.frictionless, 13))
        ui.frictionless = !ui.frictionless;
    x += 112 + 24;
    // ロボット同士がこすれるときの摩擦（0 = つるつる）
    x += slider(x, y1, h, L("接触の摩擦", "Contact fric"), "%.2f", ui.contactFriction, base.robot_contact_friction, 0.0, 1.0, 0.05, 5, active);
    x += 16;

    // 機体ごとのカメラの視野の強調表示（前 / 後ろ）。その機体にそのカメラが無ければ押せない。
    // 最高速・加速・キック・視野角などの性能は「機体の設定変更」→「形を編集」で変える（設定ファイルに保存できる）
    static const char* kLabels[4] = {"A0", "D0", "A1", "D1"};
    x = 12;
    text(L("視野 [V]", "View [V]"), x, y2 + 2, 14, LIGHTGRAY);
    x += 64;
    for (int slot = 0; slot < 4; slot++) {
        Color c = kTeam[slot / 2];
        const Robot* robot = nullptr;
        for (const Robot& r : w.robots)
            if (r.label == kLabels[slot] && !r.disabled) robot = &r;
        if (!robot) c = Fade(c, 0.45f);
        text(displayName(kLabels[slot]).c_str(), x, y2 + 3, 14, c);
        bool front = robot && hasFrontCam(*robot), back = robot && hasBackCam(*robot);
        auto camButton = [&](float bx, const char* label, bool& on, bool available) {
            Rectangle r = {bx, y2 - 1, 46, h + 1};
            if (!available) {
                DrawRectangleRounded(r, 0.25f, 6, {40, 40, 46, 255});
                Vector2 m = MeasureTextEx(gFont, label, 13, gJapanese ? 0.0f : 1.3f);
                text(label, r.x + (r.width - m.x) / 2, r.y + (r.height - m.y) / 2, 13, {90, 90, 98, 255});
                return;
            }
            if (button(r, label, on, 13)) on = !on;
        };
        camButton(x + 66, L("前", "Fr"), ui.showFrontCam[slot], front);
        camButton(x + 116, L("後ろ", "Bk"), ui.showBackCam[slot], back);
        x += 176;
    }

    const char* hint = L("性能（最高速・加速・キック・視野角）は「機体の設定変更」で", "Speed, accel, kick, FOV: Robot setup");
    const Rectangle q = {(float)(gWinW - kPanelW - 8 - 24), y2 - 1, 24, h + 1};
    float hx = q.x - 8 - MeasureTextEx(gFont, hint, 13, 0).x;
    if (hx > x) text(hint, hx, y2 + 3, 13, GRAY);
    helpButton(ui.helpOpen, 6, q);
    {
        std::vector<const char*> lines = {
            L("ボール減速: 転がるボールが遅くなる強さ（大きいほどすぐ止まる）", "Ball decel: how fast a rolling ball slows down"),
            L("摩擦なし: 置いた・投げたボールが、ロボットに触れるまで減らない（B）", "No friction: the ball keeps its speed until touched (B)"),
            L("接触の摩擦: ロボット同士がこすれるときの摩擦（0 = つるつる）", "Contact fric: robot-robot rubbing (0 = none)"),
            L("視野 前 / 後ろ: その機体のカメラの範囲を出す（V で全部）", "View front / back: show the camera range (V: all)"),
            L("最高速・加速・キック・遅れ・カメラの視野角は、機体ごとに", "Speed, accel, kick, delay and camera FOV are per robot:"),
            L("  「機体の設定変更」→「形を編集」で変え、設定ファイルに保存できる", "  Robot setup -> Edit shape (saved in the .team file)"),
        };
        lines.push_back(L("白線 = 基準値。右クリックで基準値に戻す / 数字を押すと打ち込める", "White mark = base. Right-click resets / click the number to type"));
        floatHelp(ui.helpOpen, 6, q, lines);
    }
}

// 審判ログの 1 行ぶんの文章（右の欄の幅に収まる短さにしてある）
const char* logLine(const RefEvent& e) {
    const char* team = e.team == 0 ? L("青", "Blue") : L("黄", "Yellow");
    switch (e.kind) {
        case RefEvent::Kickoff: return L("キックオフ", "Kickoff");
        // 「黄の得点（青 0 - 1 黄）」: どちらが入れたかと、どちらの点かを書く
        case RefEvent::Goal: return TextFormat(L("%sの得点（青 %d - %d 黄）", "Goal for %s (Blue %d - %d Yellow)"), team, e.score[0], e.score[1]);
        case RefEvent::LackOfProgress: return "Lack of Progress";
        case RefEvent::OutOfBounds: {
            const char* why = e.reason == "wall" ? L("壁", "wall") : e.reason == "penalty area" ? L("エリア進入", "area") : L("手動", "manual");
            return TextFormat(L("場外: %s（%s）", "Out: %s (%s)"), displayName(e.label).c_str(), why);
        }
        case RefEvent::Return: return TextFormat(L("復帰: %s", "Return: %s"), displayName(e.label).c_str());
        case RefEvent::Pushing: return L("プッシング", "Pushing");
        case RefEvent::PushingNoGoal: return L("プッシング（得点なし）", "Pushing (no goal)");
        case RefEvent::MultipleDefense: return TextFormat(L("マルチプル: %s を移動", "Multiple: %s moved"), displayName(e.label).c_str());
        case RefEvent::PushedOut: return TextFormat(L("Pushed out: %s（退場なし）", "Pushed out: %s (no penalty)"), displayName(e.label).c_str());
    }
    return "";
}

// 審判ログ（右の欄の「ログ」タブの中身）。新しい判定が下に足されていく。
// マウスのホイールで前の判定へさかのぼれる
void drawRefLog(const World& w, Ui& ui, Rectangle box) {
    text(TextFormat(L("審判ログ  %d 件", "Referee log  %d"), (int)w.ref_log.size()), box.x, box.y, 16, RAYWHITE);
    const float lineH = 20, top = box.y + 26, bottom = box.y + box.height - 22;
    int rows = std::max(1, (int)((bottom - top) / lineH));
    int total = (int)w.ref_log.size();
    if (CheckCollisionPointRec(GetMousePosition(), box)) ui.logScroll += (int)GetMouseWheelMove();
    ui.logScroll = std::clamp(ui.logScroll, 0, std::max(0, total - rows));
    int first = std::max(0, total - rows - ui.logScroll);
    for (int i = first; i < std::min(total, first + rows); i++) {
        const RefEvent& e = w.ref_log[i];
        float y = top + (i - first) * lineH;
        Color c = e.kind == RefEvent::Goal ? RAYWHITE : e.kind == RefEvent::OutOfBounds ? Color{255, 120, 120, 255}
                  : e.kind == RefEvent::Kickoff || e.kind == RefEvent::Return ? GRAY : ORANGE;
        text(TextFormat("%d:%04.1f", (int)(e.time / 60), std::fmod(e.time, 60.0)), box.x, y, 14, GRAY);
        text(logLine(e), box.x + 50, y, 14, c);
    }
    if (total == 0) text(L("まだ判定はありません", "No calls yet"), box.x, top, 14, GRAY);
    text(ui.logScroll > 0 ? L("ホイールで最新へ戻る", "wheel: back to latest") : L("ホイールで前の判定へ", "wheel: older calls"), box.x,
         box.y + box.height - 16, 13, GRAY);
}

// 実機プログラムの状態番号（Attack / Defence の変数 A）に付けた名前。知らない番号なら空文字を返す。
// 実機のソースにコメントがある状態はその言葉を、無い状態（* 印）は処理の中身から付けた名前を使っている
const char* stateName(const std::string& brain, int state) {
    return "";
}

// 行動ログの 1 行ぶんの文章（機体の名前は別に出す）
const char* robotLogLine(const RobotEvent& e) {
    switch (e.kind) {
        case RobotEvent::Kick: return L("キック", "kick");
        case RobotEvent::KickMiss: return L("キック（ボールなし）", "kick (no ball)");
        case RobotEvent::Catch: return L("ボールを保持", "caught ball");
        case RobotEvent::Release: return L("ボールが離れた", "lost hold");
        case RobotEvent::BallFound: return L("ボールが見えた", "ball found");
        case RobotEvent::BallLost: return L("ボールを見失った", "ball lost");
        case RobotEvent::LineOn: return L("ライン反応", "line on");
        case RobotEvent::LineOff: return L("ラインから離れた", "line off");
        case RobotEvent::DribbleOn: return L("ドリブラー 入", "dribbler on");
        case RobotEvent::DribbleOff: return L("ドリブラー 切", "dribbler off");
        case RobotEvent::State: {
            // 名前が分かる状態は「→ 番号 名前」、分からなければ番号だけ
            const char* name = stateName(e.brain, e.to);
            return name[0] ? TextFormat(L("→ %d %s", "> %d %s"), e.to, name) : TextFormat(L("状態 %d → %d", "state %d > %d"), e.from, e.to);
        }
    }
    return "";
}

// ロボットの行動ログ（「ログ」タブの中身）。上のボタンで選んだ 1 台ぶんだけを出す
void drawRobotLog(const World& w, Ui& ui, Rectangle box) {
    static const char* kLabels[4] = {"A0", "D0", "A1", "D1"};
    const float bw = (box.width - 3 * 5) / 4;
    for (int i = 0; i < 4; i++) {
        if (button({box.x + i * (bw + 5), box.y, bw, 24}, displayName(kLabels[i]).c_str(), ui.logRobot == i, 12) && ui.logRobot != i) {
            ui.logRobot = i;
            ui.logScroll = 0;
        }
    }
    bool present = false;  // 選んだ機体がいまフィールドに出る設定か
    for (const Robot& r : w.robots) present = present || speedSlot(r.label) == ui.logRobot;
    std::vector<const RobotEvent*> shown;
    for (const RobotEvent& e : w.robot_log)
        if (speedSlot(e.label) == ui.logRobot) shown.push_back(&e);
    text(TextFormat(L("%s の行動  %d 件", "%s  %d events"), kLabels[ui.logRobot], (int)shown.size()), box.x, box.y + 32, 15,
         kTeam[ui.logRobot / 2]);
    // 強調をまとめて消すボタン（強調している処理があるときだけ）
    if (!ui.logMarks.empty() && button({box.x + box.width - 84, box.y + 29, 84, 22}, L("強調を消す", "Clear marks"), false, 13))
        ui.logMarks.clear();
    const float lineH = 20, top = box.y + 56, bottom = box.y + box.height - 40;
    int rows = std::max(1, (int)((bottom - top) / lineH));
    int total = (int)shown.size();
    Vector2 mouse = GetMousePosition();
    if (CheckCollisionPointRec(mouse, box)) ui.logScroll += (int)GetMouseWheelMove();
    ui.logScroll = std::clamp(ui.logScroll, 0, std::max(0, total - rows));
    int first = std::max(0, total - rows - ui.logScroll);
    for (int i = first; i < std::min(total, first + rows); i++) {
        const RobotEvent& e = *shown[i];
        float y = top + (i - first) * lineH;
        bool strong = e.kind == RobotEvent::Kick || e.kind == RobotEvent::KickMiss || e.kind == RobotEvent::Catch ||
                      e.kind == RobotEvent::Release;
        // 行をクリックすると、その行と同じ処理をすべて強調する。強調中の行をもう一度クリックすると解除
        Rectangle row = {box.x - 6, y - 2, box.width + 12, lineH};
        int mark = -1;
        for (size_t k = 0; k < ui.logMarks.size(); k++)
            if (ui.logMarks[k].matches(e)) mark = (int)k;
        bool hover = CheckCollisionPointRec(mouse, row);
        if (hover && pressed(MOUSE_BUTTON_LEFT)) {
            if (mark >= 0) ui.logMarks.erase(ui.logMarks.begin() + mark);
            else ui.logMarks.push_back({e.kind, e.kind == RobotEvent::State ? e.to : -1, e.kind == RobotEvent::State ? e.brain : ""});
            mark = mark >= 0 ? -1 : 0;
        }
        if (mark >= 0) {
            DrawRectangleRec(row, {150, 120, 20, 255});
            DrawRectangleRec({row.x, row.y, 3, row.height}, YELLOW);
        } else if (hover) {
            DrawRectangleRec(row, {44, 44, 52, 255});
        }
        text(TextFormat("%d:%04.1f", (int)(e.time / 60), std::fmod(e.time, 60.0)), box.x, y, 14, mark >= 0 ? RAYWHITE : GRAY);
        text(robotLogLine(e), box.x + 50, y, 14, mark >= 0 ? RAYWHITE : strong ? ORANGE : e.kind == RobotEvent::State ? SKYBLUE : LIGHTGRAY);
    }
    if (total == 0)
        text(!present ? L("この機体は出ていません", "This robot is not on the field") : L("まだ記録はありません", "Nothing yet"), box.x, top, 14, GRAY);
    text(L("行をクリック: 同じ処理を強調", "click a row: mark that action"), box.x, box.y + box.height - 34, 13, GRAY);
    text(ui.logScroll > 0 ? L("ホイールで最新へ戻る", "wheel: back to latest") : L("ホイールで前の記録へ", "wheel: older"), box.x,
         box.y + box.height - 16, 13, GRAY);
}

// アイコンの絵（ボタンの中に描く）。c = 中心、s = 大きさ（半分の幅）
enum class Icon { Play, Pause, Step, Reset, KickBlue, KickMid, KickYellow };
void drawIcon(Icon icon, Vector2 c, float s, Color col) {
    switch (icon) {
    case Icon::Play: DrawTriangle({c.x - s * 0.6f, c.y - s}, {c.x - s * 0.6f, c.y + s}, {c.x + s, c.y}, col); break;
    case Icon::Pause:
        DrawRectangleRec({c.x - s * 0.7f, c.y - s, s * 0.5f, 2 * s}, col);
        DrawRectangleRec({c.x + s * 0.2f, c.y - s, s * 0.5f, 2 * s}, col);
        break;
    case Icon::Step:
        DrawTriangle({c.x - s, c.y - s}, {c.x - s, c.y + s}, {c.x + s * 0.5f, c.y}, col);
        DrawRectangleRec({c.x + s * 0.55f, c.y - s, s * 0.35f, 2 * s}, col);
        break;
    case Icon::Reset:
        DrawRing(c, s * 0.75f, s, 60, 360, 24, col);  // 時計回りの矢印の輪
        DrawTriangle({c.x + s * 0.15f, c.y - s * 1.35f}, {c.x + s * 0.15f, c.y - s * 0.35f}, {c.x + s * 0.9f, c.y - s * 0.85f}, col);
        break;
    default: {  // キックオフ: ボールと、攻める向きの矢印（中立は上下の印）
        DrawRing(c, s * 0.35f, s * 0.55f, 0, 360, 20, col);
        if (icon == Icon::KickMid) {
            DrawRectangleRec({c.x - 1, c.y - s * 1.2f, 2, s * 0.45f}, col);
            DrawRectangleRec({c.x - 1, c.y + s * 0.75f, 2, s * 0.45f}, col);
        } else {
            const float d = icon == Icon::KickBlue ? 1.0f : -1.0f;  // 青は右（黄のゴール）へ、黄は左へ
            DrawLineEx({c.x + d * s * 0.7f, c.y}, {c.x + d * s * 1.5f, c.y}, 2, col);
            DrawTriangle({c.x + d * s * 1.8f, c.y}, {c.x + d * s * 1.35f, c.y - s * 0.4f * d}, {c.x + d * s * 1.35f, c.y + s * 0.4f * d}, col);
        }
    }
    }
}

// マウスを重ねたときに出す名前（右の欄を描き終えてから、いちばん上に描く）
const char* gTip = nullptr;
Rectangle gTipAt = {};

// アイコンのボタン。重ねると tip の名前が上に出る
bool iconButton(Rectangle r, Icon icon, const char* tip, bool active = false, Color fg = RAYWHITE, Color border = BLANK) {
    bool pressed = button(r, "", active);
    if (border.a) DrawRectangleRoundedLinesEx(r, 0.25f, 6, 2, border);
    drawIcon(icon, {r.x + r.width / 2, r.y + r.height / 2}, std::min(r.width, r.height) * 0.22f, fg);
    if (CheckCollisionPointRec(GetMousePosition(), r)) {
        gTip = tip;
        gTipAt = r;
    }
    return pressed;
}

// まとまりの見出しと「？」ボタン。押すと使い方を開く・閉じる
void sectionHeader(Ui& ui, const char* title, int help, float x, float& y, float wid) {
    text(title, x, y + 3, 14, LIGHTGRAY);
    helpButton(ui.helpOpen, help, {x + wid - 22, y, 22, 20});
    y += 24;
}

// 右の欄。上から「試合（練習）の操作」「機体」「設定」の 3 つのまとまり
void drawPanel(const World& w, Ui& ui) {
    const float x = gWinW - kPanelW + 12, wid = kPanelW - 24, h = 28, gap = 5;
    const float half = (wid - gap) / 2, third = (wid - 2 * gap) / 3;
    float y = 10;
    gTip = nullptr;
    DrawRectangle(gWinW - kPanelW, 0, kPanelW, gWinH, {24, 24, 28, 255});

    // モードの切り替えと、ログのタブ。ログは「見る場所」を切り替えるだけで、試合や練習はそのまま続く
    if (button({x, y, third, h}, L("試合 [1]", "Match [1]"), !ui.practice, 15)) {
        if (ui.practice) { ui.practice = false; ui.rebuild = true; }
        ui.logOpen = false;
    }
    if (button({x + third + gap, y, third, h}, L("練習 [2]", "Practice [2]"), ui.practice, 15)) {
        if (!ui.practice) { ui.practice = true; ui.rebuild = true; }
        ui.logOpen = false;
    }
    if (button({x + 2 * (third + gap), y, third, h}, L("ログ [L]", "Log [L]"), ui.logOpen, 15)) ui.logOpen = !ui.logOpen;
    y += h + 8;

    if (!ui.practice) {
        text(TextFormat("%d  -  %d", w.score[0], w.score[1]), x, y, 34, RAYWHITE);
        text(TextFormat(L("%.1f 秒", "%.1f s"), w.time), x + 138, y + 10, 16, LIGHTGRAY);
        y += 38;
        text(TextFormat(L("LoP %d 回 ・ プッシング %d 回 ・ マルチプル %d 回", "LoP %d / Pushing %d / Multiple %d"), w.ball_resets,
                        w.pushing_calls, w.multiple_defense_calls),
             x, y, 12, GRAY);
        y += 20;
    } else {
        text(TextFormat(L("練習   %.1f 秒（審判なし・得点なし）", "Practice   %.1f s (no referee)"), w.time), x, y + 2, 14, LIGHTGRAY);
        y += 24;
    }

    // ── 操作 ──
    sectionHeader(ui, ui.practice ? L("練習の操作", "Practice") : L("試合の操作", "Match"), 1, x, y, wid);
    if (ui.helpOpen == 1)
        helpBox({L("▶ 再生 / 一時停止（SPACE）", "Play / pause (SPACE)"), L("コマ送りモード（N）: 止めて → で 1 コマ、Shift で 10 コマ", "Step mode (N): right = 1 frame, Shift = 10"),
                 L("  ← で前の様子を見るだけの巻き戻し（そこからは続けない）", "  Left: rewind view only (cannot resume there)"),
                 L("↺ リセット: 最初からやり直す（R）", "Reset: start over (R)"),
                 L("青攻撃・中立・黄攻撃: キックオフし直す（K = 中立）", "Kickoff: blue / neutral / yellow (K)"),
                 L("速さ: 押した倍率で再生（↑↓ でも変わる）", "Speed: click a rate (up/down keys)"),
                 L("フィールドの何もない所: クリックでボールを置く", "Empty field: click = place ball"),
                 L("  引いて離すと逆へ転がる", "  pull and release = shoot"), L("ロボットを押したまま動かす: 移動", "Drag a robot: move it")},
                x, y, wid);
    if (iconButton({x, y, third, 34}, ui.paused ? Icon::Play : Icon::Pause,
                   ui.paused ? L("再生 [SPACE]", "Play [SPACE]") : L("一時停止 [SPACE]", "Pause [SPACE]"), ui.paused)) {
        ui.paused = !ui.paused;
        if (!ui.paused) ui.stepMode = false;  // 再生したらコマ送りモードは終わり
    }
    if (iconButton({x + third + gap, y, third, 34}, Icon::Step, L("コマ送りモード [N]（→ で 1 コマ）", "Step mode [N] (right arrow)"), ui.stepMode)) {
        ui.stepMode = !ui.stepMode;
        ui.paused = true;
    }
    if (iconButton({x + 2 * (third + gap), y, third, 34}, Icon::Reset, L("リセット（最初から）[R]", "Reset [R]"))) ui.rebuild = true;
    y += 34 + gap;
    if (!ui.practice) {
        const Icon icons[3] = {Icon::KickBlue, Icon::KickMid, Icon::KickYellow};
        const char* tips[3] = {L("青のキックオフでやり直す", "Kickoff: blue"), L("中立のキックオフでやり直す [K]", "Kickoff: neutral [K]"),
                               L("黄のキックオフでやり直す", "Kickoff: yellow")};
        const Color cols[3] = {kTeam[0], LIGHTGRAY, kTeam[1]};
        for (int k = 0; k < 3; k++)
            if (iconButton({x + k * (third + gap), y, third, 28}, icons[k], tips[k], false, cols[k], cols[k])) {
                ui.kickoff = true;
                ui.kickoffTeam = k == 1 ? -1 : k / 2;
            }
        y += 28 + gap;
    }
    // 再生の速さ: 0.25 刻みのスライダー（0.25〜8 倍）
    text(TextFormat(L("再生の速さ（いま %.2f 倍）", "Speed (now x%.2f)"), ui.speed), x, y + 3, 12, GRAY);
    helpButton(ui.helpOpen, 4, {x + wid - 22, y, 22, 20});
    y += 24;
    if (ui.helpOpen == 4 && !ui.practice)
        helpBox({L("速さ: スライダーで 0.25 刻み（↑↓ キー、右クリックで 1 倍）", "Speed: slider, 0.25 steps (up/down, right-click = x1)"),
                 L("自動審判 入: 場外・Lack of Progress・プッシング・", "Auto ref ON: out, LoP, pushing,"),
                 L("  マルチプルディフェンス・得点を自動でとる（A）", "  multiple defense, goals (A)"),
                 L("取るまでの秒数: 2 台がエリアに入った状態が、", "Call after: seconds two robots must"),
                 L("  この時間続いたら取る（0 = すぐ）", "  stay in the area (0 = at once)"),
                 L("自動審判 切: 得点も「青の得点」「黄の得点」で", "Auto ref OFF: score with the"),
                 L("  自分で決める（G / H）", "  blue / yellow goal buttons (G / H)"),
                 L("Lack of Progress: ボールを近くの中立点へ置く（P）", "Lack of Progress: ball to a neutral spot (P)")},
                x, y, wid);
    if (ui.helpOpen == 4 && ui.practice)
        helpBox({L("速さ: スライダーで 0.25 刻み（↑↓ キー、右クリックで 1 倍）", "Speed: slider, 0.25 steps (up/down, right-click = x1)"),
                 L("軌跡: 青い線 = 先頭のロボット、橙の線 = ボール（T）", "Trail: blue = first robot, orange = ball (T)"),
                 L("軌跡を消す: いままでの軌跡を消す（C）", "Clear trail (C)"),
                 L("ボール固定: ボールを動かないようにする（F）", "Fix ball: the ball does not move (F)"),
                 L("3 秒で戻す: 白線の外に出た機体を 3 秒で中へ", "Return 3 s: robots outside the line"),
                 L("  戻す（外の機体はクリックでもすぐ戻せる）", "  come back in 3 s (or click them)")},
                x, y, wid);
    {
        static bool dragging = false;
        const float numW = 46;
        Rectangle track = {x + 8, y + 9, wid - numW - 16, 6};
        Rectangle grab = {x, y, track.width + 16, 24};
        const Vector2 m = GetMousePosition();
        if (pressed(MOUSE_BUTTON_LEFT) && CheckCollisionPointRec(m, grab)) dragging = true;
        if (!IsMouseButtonDown(MOUSE_BUTTON_LEFT)) dragging = false;
        if (pressed(MOUSE_BUTTON_RIGHT) && CheckCollisionPointRec(m, grab)) ui.speed = 1.0;
        if (dragging) {
            const double t = std::clamp((m.x - track.x) / track.width, 0.0f, 1.0f);
            ui.speed = snapPlaySpeed(kPlaySpeedMin + t * (kPlaySpeedMax - kPlaySpeedMin));
        }
        auto at = [&](double v) { return track.x + (float)playSpeedFraction(v) * track.width; };
        DrawRectangleRounded(track, 1, 4, {70, 70, 80, 255});
        DrawRectangleRounded({track.x, track.y, at(ui.speed) - track.x, track.height}, 1, 4, {70, 110, 200, 255});
        for (double v : {1.0, 2.0, 4.0}) DrawRectangleRec({at(v) - 1, track.y - 5, 2, 16}, v == 1.0 ? RAYWHITE : Color{120, 120, 130, 255});
        DrawCircleV({at(ui.speed), track.y + 3}, 7, dragging ? RAYWHITE : LIGHTGRAY);
        text(TextFormat("x%.2f", ui.speed), track.x + track.width + 12, y + 3, 14, RAYWHITE);
        y += 28;
    }
    if (!ui.practice) {
        // 「Lack of Progress」が収まるよう、右のボタンを広めにしている
        const float refW = 98, lopW = wid - refW - gap;
        if (button({x, y, refW, h}, ui.autoReferee ? L("自動審判: 入 [A]", "Auto ref ON [A]") : L("自動審判: 切 [A]", "Auto ref OFF [A]"),
                   ui.autoReferee, 13))
            ui.autoReferee = !ui.autoReferee;
        if (button({x + refW + gap, y, lopW, h}, "Lack of Progress [P]", false, 13)) ui.neutralBall = true;
        y += h + gap;
        if (!ui.autoReferee) {
            // セルフ審判: 得点も自分で決める（押すとそのチームに 1 点入り、キックオフに戻る）
            if (button({x, y, half, h}, L("青の得点 [G]", "Blue goal [G]"), false, 14)) ui.goalFor = 0;
            if (button({x + half + gap, y, half, h}, L("黄の得点 [H]", "Yellow goal [H]"), false, 14)) ui.goalFor = 1;
            y += h + gap;
        } else {
            static int sliding = 0;  // つかんでいるか
            if (!IsMouseButtonDown(MOUSE_BUTTON_LEFT)) sliding = 0;
            text(L("マルチプルディフェンスを取るまで", "Multiple defense: call after"), x, y + 3, 12, GRAY);
            y += 22;
            slider(x, y, 21, "", L("%.1f 秒", "%.1f s"), ui.multipleDefenseTime, Params().multiple_defense_call_time, 0, 5, 0.1, 140, sliding);
            y += 26;
        }
    } else {
        if (button({x, y, half, h}, ui.trailOn ? L("軌跡: 入 [T]", "Trail: ON [T]") : L("軌跡: 切 [T]", "Trail: OFF [T]"), ui.trailOn, 14))
            ui.trailOn = !ui.trailOn;
        if (button({x + half + gap, y, half, h}, L("軌跡を消す [C]", "Clear trail [C]"), false, 14)) ui.clearTrail = true;
        y += h + gap;
        if (button({x, y, half, h}, ui.ballFixed ? L("ボール固定中 [F]", "Ball fixed [F]") : L("ボール固定 [F]", "Fix ball [F]"),
                   ui.ballFixed, 14))
            ui.ballFixed = !ui.ballFixed;
        if (button({x + half + gap, y, half, h}, ui.autoReturn ? L("3 秒で戻す: 入", "Return 3 s: ON") : L("3 秒で戻す: 切", "Return 3 s: OFF"),
                   ui.autoReturn, 13))
            ui.autoReturn = !ui.autoReturn;
        y += h + gap;
    }
    y += 6;

    // ログのタブ: ここから下を審判ログにする（上の操作は残す）
    if (ui.logOpen) {
        const float lw = (wid - 2 * gap - 26) / 2;
        if (button({x, y, lw, h}, L("審判", "Referee"), !ui.logRobots) && ui.logRobots) { ui.logRobots = false; ui.logScroll = 0; }
        if (button({x + lw + gap, y, lw, h}, L("ロボットの行動", "Robots"), ui.logRobots, 15) && !ui.logRobots) {
            ui.logRobots = true;
            ui.logScroll = 0;
        }
        helpButton(ui.helpOpen, 5, {x + wid - 26, y + (h - 22) / 2, 26, 22});
        y += h + gap;
        if (ui.helpOpen == 5)
            helpBox({L("審判: 判定（キックオフ・得点・場外など）の記録", "Referee: calls (kickoff, goal, out...)"),
                     L("ロボットの行動: 選んだ 1 台の状態の変わり目", "Robots: state changes of one robot"),
                     L("A0 / D0 / A1 / D1: どの機体のログを見るか", "A0 / D0 / A1 / D1: which robot"),
                     L("行を押す: 同じ処理の行をすべて黄色で強調", "Click a row: mark the same state"),
                     L("  もう一度押すと解除。「強調を消す」で全部解除", "  click again / Clear marks to unmark"),
                     L("ホイール: ログを上下に動かす", "Wheel: scroll")},
                    x, y, wid);
        Rectangle box = {x, y + 6, wid, gWinH - y - 14};
        if (ui.logRobots) drawRobotLog(w, ui, box);
        else drawRefLog(w, ui, box);
        return;
    }

    // ── 機体の一覧 ──（スイッチで有効・無効。行を押すとセンサー値が開く）
    bool* on = ui.slotsOn();
    sectionHeader(ui, TextFormat(L("機体（有効 %d 台）", "Robots (%d on)"), (int)on[0] + on[1] + on[2] + on[3]), 2, x, y, wid);
    if (ui.helpOpen == 2)
        helpBox({L("スイッチ: その機体を出すか（試合は続く）", "Switch: use this robot (match goes on)"),
                 L("入れる場所: 空いた中立点か、キックオフの位置から入れる", "Enter at: free neutral spot or kickoff position"),
                 L("退場 / 復帰: 手で場外を取る・戻す", "Out / Back: manual out of bounds"), L("行を押す: センサーの値を開く", "Click a row: sensor values"),
                 L("白線の外の機体: クリックで中へ戻す（練習）", "Practice: click a robot outside to bring it in")},
                x, y, wid);
    static const char* kSlot[4] = {"A0", "D0", "A1", "D1"};
    for (int slot = 0; slot < 4; slot++) {
        const int team = slot / 2;
        const Robot* robot = nullptr;
        int index = -1;
        for (size_t i = 0; i < w.robots.size(); i++)
            if (w.robots[i].label == kSlot[slot]) { robot = &w.robots[i]; index = (int)i; }
        const Color col = on[slot] ? kTeam[team] : Fade(kTeam[team], 0.45f);
        // スイッチ
        Rectangle sw = {x, y + 7, 30, 18};
        bool swHover = CheckCollisionPointRec(GetMousePosition(), sw);
        DrawRectangleRounded(sw, 1, 8, on[slot] ? Color{70, 110, 200, 255} : swHover ? Color{90, 90, 100, 255} : Color{74, 74, 84, 255});
        DrawCircleV({on[slot] ? sw.x + 21 : sw.x + 9, sw.y + 9}, 7, RAYWHITE);
        if (swHover && pressed(MOUSE_BUTTON_LEFT) && canToggle(on, slot, ui.practice) && !gSeries.running) {
            on[slot] = !on[slot];
            ui.toggleSlot = slot;  // 試合は作り直さず、その機体だけ出し入れする
        }
        // 名前と役割・状態と頭脳（押すとセンサー値を開く）
        const bool attackRole = slot % 2 == 0 || ui.doubleAttacker[team];
        const float tx = x + 38, tw = wid - 38 - (ui.practice ? 0 : 46);
        Rectangle row = {tx - 2, y, tw, 32};
        if (robot && CheckCollisionPointRec(GetMousePosition(), row)) {
            DrawRectangleRounded(row, 0.2f, 6, {36, 36, 44, 255});
            if (pressed(MOUSE_BUTTON_LEFT)) ui.openSlot = ui.openSlot == slot ? -1 : slot;
        }
        text(TextFormat("%s %s", displayName(kSlot[slot]).c_str(), attackRole ? L("アタッカー", "attacker") : L("ディフェンス", "defender")), tx, y + 1, 14, col);
        const char* status = !on[slot] || (robot && robot->disabled) ? L("無効", "off") : !robot ? "-" : !robot->onField() ? TextFormat(L("退場 %.0f 秒", "out %.0fs"), robot->penalty_left)
                                                                                       : L("場内", "in");
        const Color stCol = !on[slot] ? GRAY : robot && !robot->onField() ? ORANGE : Color{140, 210, 160, 255};
        text(status, tx, y + 17, 12, stCol);
        if (robot && robot->ctrl) {
            std::string name = robot->ctrl->name();
            const char* state = robot->onField() ? stateName(name, robot->ctrl->debugState()) : "";
            std::string tag = name.find("AIR") == 0 ? pickTag(ui, team, name.find("Attack") != std::string::npos ? 0 : 1) : "";
            std::string shown = state[0] ? std::string(state) : name;
            if (!tag.empty()) shown = "[" + clip(tag, 9) + "] " + shown;
            const float sx = tx + MeasureTextEx(gFont, status, 12, gJapanese ? 0.0f : 1.2f).x + 8;
            text(clip(shown, (int)((tx + tw - sx) / 6.5f)).c_str(), sx, y + 17, 12, GRAY);
        }
        if (!ui.practice && robot && on[slot]) {
            if (button({x + wid - 42, y + 4, 42, 24}, robot->onField() ? L("退場", "Out") : L("復帰", "Back"), false, 13)) ui.toggleOut = index;
        }
        y += 34;
        // 開いた行: センサーの値
        if (ui.openSlot == slot && robot && robot->onField()) {
            const SensorData& s = robot->last_sensor;
            int lineOn = 0;
            for (bool b : s.line) lineOn += b;
            const float ix = tx;
            if (s.ball_found) text(TextFormat(L("ボール 角度 %d 強さ %d", "ball %d deg str %d"), s.ball_angle, s.ball_strength), ix, y, 12, RAYWHITE);
            else text(L("ボール 見えない", "ball not found"), ix, y, 12, GRAY);
            const char* flag = s.ball_caught ? L("保持", "CATCH") : robot->slipping ? L("スリップ", "SLIP") : robot->cmd.dribble ? L("ドリブル", "DRIB")
                               : s.kick_ready ? "" : L("充電中", "charge");
            text(flag, x + wid - 50, y, 12, ORANGE);
            y += 15;
            text(TextFormat(L("向き %.1f ライン %d 個", "head %.1f line %d"), s.heading_deg, lineOn), ix, y, 12, RAYWHITE);
            if (robot->ctrl && robot->ctrl->debugState() >= 0)
                text(TextFormat(L("状態 %d", "st %d"), robot->ctrl->debugState()), x + wid - 50, y, 12, SKYBLUE);
            y += 15;
            text(TextFormat(L("ゴール 自 %.0f 相手 %.0f", "goal own %.0f opp %.0f"), s.own_goal_angle, s.opp_goal_angle), ix, y, 12, RAYWHITE);
            y += 15;
            text(TextFormat(L("モーター %.0f %.0f %.0f %.0f", "motor %.0f %.0f %.0f %.0f"), robot->cmd.motor[0], robot->cmd.motor[1],
                            robot->cmd.motor[2], robot->cmd.motor[3]),
                 ix, y, 12, RAYWHITE);
            y += 19;
        }
    }
    // スイッチで入れた機体をどこから入れるか（押すたびに切り替わる）
    {
        text(L("入れる場所", "Enter at"), x, y + 6, 12, GRAY);
        const float bx = x + 70, bw2 = (wid - 70 - gap) / 2;
        if (button({bx, y + 2, bw2, 24}, L("空いた中立点", "Free spot"), !ui.enterAtHome, 12)) ui.enterAtHome = false;
        if (button({bx + bw2 + gap, y + 2, bw2, 24}, L("キックオフの位置", "Kickoff pos"), ui.enterAtHome, 12)) ui.enterAtHome = true;
        y += 30;
    }
    // 機体の設定（頭脳・形・性能・設定ファイル）は、機体の一覧のすぐ下から開く
    if (button({x, y + 2, wid, h}, L("機体の設定変更（頭脳・形・性能）[E]", "Robot setup (brain, shape) [E]"), ui.versionsOpen, 13)) toggleSetup(ui);
    y += h + 10;

    // ── 設定 ──
    sectionHeader(ui, L("設定", "Setup"), 3, x, y, wid);
    if (ui.helpOpen == 3)
        helpBox({L("再ビルド: 書き換えたプログラムを作り直す（U）", "Rebuild changed programs (U)"), L("連続対戦: 何試合も回して比べる（S）", "Series (S)"),
                 L("頭脳（お手本・AIR・差し込み）は「機体の設定変更」で選ぶ", "Pick brains in Robot setup"),
                 L("  （キーの 3 / 4 でも切り替わる）", "  (or keys 3 / 4)"),
                 L("画面の下の「更新」: GitHub に新しい版があるときに出る。", "Update (bottom): shown when GitHub has a new version;"),
                 L("  押すと取り込み、作り直して開き直す（git clone のときだけ）", "  pulls, rebuilds and restarts (git clone only)")},
                x, y, wid);
    {
        const char* label = gFwBuild.running ? L("ビルド中…", "Building")
                            : GetTime() - gFwBuild.shownAt < 3.0 ? L("完了", "Done")
                            : L("再ビルド [U]", "Rebuild [U]");  // 失敗したときも同じ（理由はフィールドの左下に出る）
        if (button({x, y, half, h}, label, gFwBuild.running, 13) && !gSeries.running) startRebuild(ui);
    }
    const char* slabel = gSeries.running ? TextFormat(L("連続対戦中 %d / %d", "Series %d / %d"), gSeries.done.load(), gSeries.total)
                                         : L("連続対戦 [S]", "Series [S]");
    if (button({x + half + gap, y, half, h}, slabel, ui.seriesOpen || gSeries.running, 13)) toggleSeries(ui);
    y += h + gap;

    // 画面の下: 版の名前と、新しい版があるときだけ「更新」ボタン（GitHub の新しい版を取り込んで、作り直して開き直す）
    {
        y = gWinH - 32 - 34;
        const int st = gUpdate.state;
        const char* state = st == SelfUpdate::Checking ? L("確認中…", "checking...")
                            : st == SelfUpdate::Latest ? L("最新", "latest")
                            : st == SelfUpdate::Failed ? L("確認できない", "can't check")
                                                       : "";
        const char* ver = TextFormat(L("版 %s  %s", "Version %s  %s"), rcjVersionName(), state);
        // 版の文字を押すと、確認し直す
        Rectangle verRc = {x, y, MeasureTextEx(gFont, ver, 13, gJapanese ? 0.0f : 1.3f).x + 4, 24};
        const bool busy = st == SelfUpdate::Checking || st == SelfUpdate::Updating || st == SelfUpdate::Ready || gFwBuild.running ||
                          gSeries.running;
        text(ver, x, y + 5, 13, st == SelfUpdate::Failed ? ORANGE : LIGHTGRAY);
        // ↻: 新しい版があるかを調べ直す（起動したあとに出た版や、つながらなかったときのため）
        if (iconButton({verRc.x + verRc.width + 4, y, 30, 24}, Icon::Reset, L("新しい版を確認し直す", "Check for updates again")) && !busy)
            gUpdate.check();
        if (st == SelfUpdate::Available || st == SelfUpdate::Updating || st == SelfUpdate::Ready) {
            const char* label = st == SelfUpdate::Available && gUpdate.rebuildOnly ? L("更新の続き", "Finish update")
                                : st == SelfUpdate::Available ? TextFormat(L("更新（%d 件）", "Update (%d)"), gUpdate.behind.load())
                                                            : L("更新中…", "Updating...");
            const float ubw = 110;
            if (button({x + wid - ubw, y, ubw, 26}, label, true, 13) && st == SelfUpdate::Available && !busy) gUpdate.update();
        }
        y -= 32;  // 理由は版の行の上に出す
        if (st == SelfUpdate::Failed) {
            static std::string shown;
            std::string why = gUpdate.reason();
            if (why != shown) {
                ensureGlyphs(why);
                shown = why;
            }
            // 2 行に分けて出す（1 行 28 文字）
            size_t cut = 0;
            for (int k = 0; k < 28 && cut < why.size(); k++) {
                cut++;
                while (cut < why.size() && ((unsigned char)why[cut] & 0xC0) == 0x80) cut++;  // UTF-8 の続きのバイト
            }
            text(why.substr(0, cut).c_str(), x, y, 12, ORANGE);
            if (cut < why.size()) text(clip(why.substr(cut), 28).c_str(), x, y + 15, 12, ORANGE);
        }
    }

    // 画面の大きさ（Ctrl と + / − でも変えられる）。いつも一番下
    {
        const float by = gWinH - 32, bw = 34, bh = 24;
        text(TextFormat(gLocal.uiScale > 0 ? L("画面の大きさ %d%%", "UI size %d%%") : L("画面の大きさ %d%%（自動）", "UI size %d%% (auto)"),
                        (int)std::lround(gUi * 100)),
             x, by + 4, 13, LIGHTGRAY);
        if (button({x + wid - 2 * bw - gap, by, bw, bh}, "-", false, 16)) ui.uiZoom = -1;
        if (button({x + wid - bw, by, bw, bh}, "+", false, 16)) ui.uiZoom = +1;
    }

    // マウスを重ねたボタンの名前（いちばん上に描く）
    if (gTip) {
        Vector2 m = MeasureTextEx(gFont, gTip, 13, gJapanese ? 0.0f : 1.3f);
        float bx = std::clamp(gTipAt.x + gTipAt.width / 2 - m.x / 2 - 6, (float)(gWinW - kPanelW + 4), (float)gWinW - m.x - 16);
        Rectangle tip = {bx, gTipAt.y - m.y - 10, m.x + 12, m.y + 6};
        DrawRectangleRounded(tip, 0.3f, 6, {236, 236, 241, 255});
        text(gTip, tip.x + 6, tip.y + 3, 13, {23, 23, 28, 255});
    }
}

}  // namespace

int main(int argc, char** argv) {
    unsigned seed = 1;
    std::string shotFile;
    double shotAt = 0;
    // 起動してすぐ行うこと（--pick: 版を選ぶ、--brain: 差し込む頭脳を選ぶ、--series: 連続対戦を始める）。
    // ビルドが空くのを待って順に行う
    enum class Start { Pick, Brain, Team };
    struct StartPick { int team, role; std::string ref; Start kind; };
    std::vector<StartPick> startPicks;
    bool startSeries = false;
    Ui ui;
    if (!airUsable()) ui.brain[0] = Brain::Sample;  // AIR の実機プログラムが無い PC では、両チームともお手本から
    useAirSetup(ui, 0);
    int rewindArg = 0;
    int blueArg = -1, yellowArg = -1;  // 指定がなければ各モードの既定の台数
    bool teamArg = false, sampleArg = false;  // --team か --sample があれば、local.ini のチームの設定は読まない
    int sizeW = gWinW, sizeH = gWinH;  // 起動時のウィンドウの大きさ
    for (int i = 1; i < argc; i++) {
        if (!std::strcmp(argv[i], "--seed") && i + 1 < argc) seed = (unsigned)std::atoi(argv[++i]);
        else if (!std::strcmp(argv[i], "--practice")) ui.practice = true;
        else if (!std::strcmp(argv[i], "--sample")) {
            ui.brain[0] = ui.brain[1] = Brain::Sample;
            for (int t = 0; t < 2; t++) useAirSetup(ui, t);
            sampleArg = true;
        }
        else if (!std::strcmp(argv[i], "--manual")) ui.autoReferee = false;
        else if (!std::strcmp(argv[i], "--no-friction")) ui.frictionless = true;
        else if (!std::strcmp(argv[i], "--show-cams")) ui.toggleAllCamViews();
        else if (!std::strcmp(argv[i], "--log")) ui.logOpen = true;
        else if (!std::strcmp(argv[i], "--robot-log")) {
            ui.logOpen = ui.logRobots = true;
            // 続けて機体の名前（A0 / D0 / A1 / D1）を書くと、その機体のログを開く
            if (i + 1 < argc && speedSlot(argv[i + 1]) >= 0) ui.logRobot = speedSlot(argv[++i]);
        }
        else if (!std::strcmp(argv[i], "--speed") && i + 1 < argc) {
            double v = std::clamp(std::atof(argv[++i]), 0.4, 2 * Params().max_wheel_speed - 0.4);
            for (double& s : ui.robotSpeed) s = v;
        }
        else if (!std::strcmp(argv[i], "--mark-line")) ui.logMarks.push_back({RobotEvent::LineOn, -1, ""});  // 動作確認用: ライン反応を強調
        else if (!std::strcmp(argv[i], "--blue") && i + 1 < argc) blueArg = std::atoi(argv[++i]);
        else if (!std::strcmp(argv[i], "--yellow") && i + 1 < argc) yellowArg = std::atoi(argv[++i]);
        else if (!std::strcmp(argv[i], "--size") && i + 2 < argc) { sizeW = std::atoi(argv[++i]); sizeH = std::atoi(argv[++i]); }
        else if (!std::strcmp(argv[i], "--shot") && i + 2 < argc) { shotFile = argv[++i]; shotAt = std::atof(argv[++i]); }
        else if (!std::strcmp(argv[i], "--versions")) ui.versionsOpen = true;
        else if (!std::strcmp(argv[i], "--play")) ui.paused = false;
        else if (!std::strcmp(argv[i], "--step-mode")) ui.stepMode = true;  // コマ送りモードで始める
        else if (!std::strcmp(argv[i], "--rewind") && i + 1 < argc) rewindArg = std::atoi(argv[++i]);  // 動作確認用: 何コマ巻き戻して見せるか
        else if (!std::strcmp(argv[i], "--edit-shape") && i + 1 < argc) {
            ui.versionsOpen = true;
            ui.shapeFor = !std::strcmp(argv[++i], "yellow") ? 1 : 0;
        }
        else if ((!std::strcmp(argv[i], "--pick") || !std::strcmp(argv[i], "--brain")) && i + 3 < argc) {
            int team = !std::strcmp(argv[i + 1], "yellow") ? 1 : 0;
            int role = !std::strcmp(argv[i + 2], "defence") ? 1 : 0;
            startPicks.push_back({team, role, argv[i + 3], !std::strcmp(argv[i], "--brain") ? Start::Brain : Start::Pick});
            i += 3;
        }
        else if (!std::strcmp(argv[i], "--team") && i + 2 < argc) {
            startPicks.push_back({!std::strcmp(argv[i + 1], "yellow") ? 1 : 0, 0, argv[i + 2], Start::Team});
            teamArg = true;
            i += 2;
        }
        else if (!std::strcmp(argv[i], "--series")) startSeries = ui.seriesOpen = true;
    }
    // 前に画面で選んだチームの設定ファイル（--team / --sample のときは使わない）
    gLocal.read(localIniPath());  // 画面の大きさの倍率は、--team などのときも使う
    if (teamArg || sampleArg) {
        gSaveLocal = false;
    } else {
        for (int t = 1; t >= 0; t--)
            if (const std::string& file = gLocal.teamFile[t]; !file.empty() && std::filesystem::exists(file))
                startPicks.insert(startPicks.begin(), {t, 0, file, Start::Team});
    }

    // --blue / --yellow の台数: 1 台ならアタッカー、2 台なら両方
    for (int t = 0; t < 2; t++) {
        int n = t == 0 ? blueArg : yellowArg;
        if (n < 0) continue;
        n = std::clamp(n, ui.practice ? 0 : 1, 2);
        ui.slotsOn()[t * 2] = n >= 1;
        ui.slotsOn()[t * 2 + 1] = n >= 2;
    }

    World w(seed);
    buildWorld(w, ui, seed);

    const double dt = 0.001;
    double pending = 0;  // まだ進めていないシミュレーション時間

    // 練習モードの軌跡
    std::vector<Vec2> robotTrail, ballTrail;
    double nextTrail = 0;
    auto recordTrail = [&]() {
        if (!ui.practice || !ui.trailOn || w.robots.empty() || w.time < nextTrail) return;
        nextTrail = w.time + 0.02;
        // 軌跡は、有効になっている最初の機体（ふつうは青）
        const Robot* target = &w.robots[0];
        for (const Robot& r : w.robots)
            if (!r.disabled) { target = &r; break; }
        robotTrail.push_back(target->pos);
        ballTrail.push_back(w.ball.pos);
        if (robotTrail.size() > 3000) {  // 古いぶんから捨てる（約 1 分ぶん残す）
            robotTrail.erase(robotTrail.begin(), robotTrail.begin() + 500);
            ballTrail.erase(ballTrail.begin(), ballTrail.begin() + 500);
        }
    };

    // 見るだけの巻き戻し: 0.02 秒ごとに位置を覚える（約 1 分ぶん）
    History hist(3000);
    double nextHist = 0;
    auto recordHistory = [&]() {
        if (w.time < nextHist) return;
        nextHist = w.time + kFrameStep - 1e-9;
        HistoryFrame f;
        f.time = w.time;
        f.ball = w.ball.pos;
        for (const Robot& r : w.robots) f.robots.push_back({r.pos, r.theta, r.onField()});
        hist.record(f);
    };

    SetTraceLogLevel(LOG_WARNING);
    // 端をつかんで広げたり、左上の緑のボタンでフルスクリーンにしたりできるようにする
    SetConfigFlags(FLAG_WINDOW_RESIZABLE);
    // 配る版（VERSION ファイルがある）は、タイトルに版の名前を出す
#ifndef RCJ_VERSION
#define RCJ_VERSION "dev"
#endif
    const std::string title = std::strcmp(RCJ_VERSION, "dev") ? std::string("rcj-sim ") + RCJ_VERSION : "rcj-sim";
    InitWindow(std::max(sizeW, kMinW), std::max(sizeH, kMinH), title.c_str());
    setUiScale(gLocal.uiScale > 0 ? gLocal.uiScale : autoUiScale());
    if (gUi != 1) {  // 倍率のぶんウィンドウを大きくして、画面の真ん中に置き直す
        int m = GetCurrentMonitor();
        int ww = std::min((int)(std::max(sizeW, kMinW) * gUi), GetMonitorWidth(m));
        int wh = std::min((int)(std::max(sizeH, kMinH) * gUi), GetMonitorHeight(m) * 9 / 10);
        SetWindowSize(ww, wh);
        SetWindowPosition(std::max(0, (GetMonitorWidth(m) - ww) / 2), std::max(30, (GetMonitorHeight(m) - wh) / 2));
    }
    if (gLocal.uiScale <= 0) setRatioUiScale();  // 手で決めていなければ、窓の大きさに対する割合で
    updateLayout((int)(GetScreenWidth() / gUi), (int)(GetScreenHeight() / gUi));
    SetTargetFPS(60);
    loadUiFont();

    // 前回の更新の後片付けをして、新しい版があるかを調べ始める（画面の保存のときは調べない）
    removeOldExecutable();
    if (shotFile.empty()) gUpdate.check();

    if (!shotFile.empty()) {
        while (w.time < shotAt) {
            w.step(dt);
            recordTrail();
            recordHistory();
        }
        ui.paused = true;
        for (int k = 0; k < rewindArg; k++) hist.stepBack();
    }

    int frames = 0;
    Robot* dragged = nullptr;  // つかんで動かしているロボット
    int sliding = 0;           // つかんでいるスライダーの番号（0 = なし）
    Vec2 grabOffset;           // つかんだ位置とロボット中心のずれ（つかんだ瞬間に飛ばないように）
    bool movingBall = false;   // ボールを置いて、転がす向きを引いているところ
    Vec2 throwFrom;            // ボールを置いた位置
    while (!WindowShouldClose()) {
        // 浮かぶ使い方の囲み: 囲みの上のクリックは下に渡さず、外を押したら閉じる
        {
            gClickEaten = false;
            const Vector2 m = GetMousePosition();
            if (IsMouseButtonPressed(MOUSE_BUTTON_LEFT) || IsMouseButtonPressed(MOUSE_BUTTON_RIGHT)) {
                const PopupClick c = popupClick(gFloatShown, CheckCollisionPointRec(m, gFloatBox), CheckCollisionPointRec(m, gFloatButton));
                gClickEaten = c.eat;
                if (c.close) ui.helpOpen = 0;
            }
            gFloatShown = false;
        }
        SetExitKey(gTypingId >= 0 ? KEY_NULL : KEY_ESCAPE);  // 打ち込み中の Esc は「やめる」で、窓は閉じない
        // 画面の大きさ: Ctrl（Mac は Command）と +・−・0。日本語のキーボードの「+」は ; の位置のキーになる
        bool ctrl = IsKeyDown(KEY_LEFT_CONTROL) || IsKeyDown(KEY_RIGHT_CONTROL) || IsKeyDown(KEY_LEFT_SUPER) || IsKeyDown(KEY_RIGHT_SUPER);
        if (ctrl && (IsKeyPressed(KEY_EQUAL) || IsKeyPressed(KEY_SEMICOLON) || IsKeyPressed(KEY_KP_ADD))) ui.uiZoom = +1;
        if (ctrl && (IsKeyPressed(KEY_MINUS) || IsKeyPressed(KEY_KP_SUBTRACT))) ui.uiZoom = -1;
        if (ctrl && IsKeyPressed(KEY_ZERO)) ui.uiZoom = 2;
        if (ui.uiZoom) {
            if (ui.uiZoom == 2) {  // 0: 手で決めた大きさをやめて、窓の大きさに対する割合に戻す
                gLocal.uiScale = 0;
                setRatioUiScale();
            } else {
                setUiScale(gUi + 0.25f * ui.uiZoom);
                gLocal.uiScale = gUi;
                if (!IsWindowMaximized() && !IsWindowFullscreen() && (GetScreenWidth() < kMinW * gUi || GetScreenHeight() < kMinH * gUi))
                    SetWindowSize(std::max(GetScreenWidth(), (int)(kMinW * gUi)), std::max(GetScreenHeight(), (int)(kMinH * gUi)));
            }
            ui.uiZoom = 0;
            if (gJapanese) reloadFont();
            saveLocalSettings();
        } else if (gLocal.uiScale <= 0 && IsWindowResized()) {  // 窓の大きさが変わったら、倍率も合わせる
            const float before = gUi;
            setRatioUiScale();
            if (gUi != before && gJapanese) reloadFont();
        }
        updateLayout((int)(GetScreenWidth() / gUi), (int)(GetScreenHeight() / gUi));
        // キー操作（ボタンと同じ動き）。スライダーに数字を打ち込んでいる間は止める
        auto key = [](int k) { return gTypingId < 0 && IsKeyPressed(k); };
        if (key(KEY_ONE) && ui.practice) { ui.practice = false; ui.rebuild = true; }
        if (key(KEY_TWO) && !ui.practice) { ui.practice = true; ui.rebuild = true; }
        if (key(KEY_SPACE)) {
            ui.paused = !ui.paused;
            if (!ui.paused) ui.stepMode = false;  // 再生したらコマ送りモードは終わり
        }
        if (key(KEY_N)) {
            ui.stepMode = !ui.stepMode;
            ui.paused = true;
        }
        // コマ送りモード: → で 1 コマ、Shift+→ で 10 コマ（押し続けると繰り返す）
        // ← で見るだけの巻き戻し（前の様子を表示するだけ）。巻き戻している間の → は、いまへ向かって表示を戻す
        {
            const bool right = gTypingId < 0 && (IsKeyPressed(KEY_RIGHT) || IsKeyPressedRepeat(KEY_RIGHT));
            const bool left = gTypingId < 0 && (IsKeyPressed(KEY_LEFT) || IsKeyPressedRepeat(KEY_LEFT));
            const bool shift = IsKeyDown(KEY_LEFT_SHIFT) || IsKeyDown(KEY_RIGHT_SHIFT);
            const int frames = shift ? 10 : 1;
            if (ui.stepMode && left)
                for (int k = 0; k < frames; k++) hist.stepBack();
            ui.stepAmount = 0;
            if (ui.stepMode && right && hist.viewingPast()) {
                for (int k = 0; k < frames; k++) hist.stepForward();
            } else {
                ui.stepAmount = frameStepAdvance(ui.stepMode, right, shift);
            }
            if (!ui.stepMode || !ui.paused) hist.toPresent();
        }
        if (key(KEY_UP)) ui.speed = stepPlaySpeed(ui.speed, +1);
        if (key(KEY_DOWN)) ui.speed = stepPlaySpeed(ui.speed, -1);
        if (key(KEY_R)) ui.rebuild = true;
        if (key(KEY_L)) ui.logOpen = !ui.logOpen;
        if (key(KEY_V)) ui.toggleAllCamViews();
        if (key(KEY_B)) ui.frictionless = !ui.frictionless;
        if (key(KEY_U) && !gSeries.running) startRebuild(ui);
        if (key(KEY_E)) toggleSetup(ui);
        if (key(KEY_S)) toggleSeries(ui);
        if (gFwBuild.poll()) ui.rebuild = true;  // 再ビルドできたので、新しい版で最初から
        if (!gSeries.running) {
            if (key(KEY_THREE)) cycleBrain(ui, 0);
            if (key(KEY_FOUR)) cycleBrain(ui, 1);
        }
        if (!ui.practice) {
            if (key(KEY_K)) { ui.kickoff = true; ui.kickoffTeam = -1; }
            if (key(KEY_A)) ui.autoReferee = !ui.autoReferee;
            if (key(KEY_P)) ui.neutralBall = true;
            if (!ui.autoReferee && key(KEY_G)) ui.goalFor = 0;
            if (!ui.autoReferee && key(KEY_H)) ui.goalFor = 1;
        } else {
            if (key(KEY_C)) ui.clearTrail = true;
            if (key(KEY_T)) ui.trailOn = !ui.trailOn;
            if (key(KEY_F)) ui.ballFixed = !ui.ballFixed;
        }

        // 押されたボタンを世界へ反映する
        if (ui.rebuild) {
            buildWorld(w, ui, seed);
            pending = 0;
            dragged = nullptr;
            ui.clearTrail = true;
            hist.clear();
            nextHist = 0;
        } else {
            if (ui.kickoff) w.kickoff(ui.kickoffTeam);
            if (ui.neutralBall) w.placeBallNeutral();
            if (ui.goalFor >= 0) w.awardGoal(ui.goalFor);
            if (ui.toggleSlot >= 0 && ui.toggleSlot < (int)w.robots.size())
                w.setEnabled(w.robots[ui.toggleSlot], ui.slotsOn()[ui.toggleSlot], ui.enterAtHome);
            if (ui.toggleOut >= 0 && ui.toggleOut < (int)w.robots.size()) {
                Robot& r = w.robots[ui.toggleOut];
                if (r.onField()) w.sendOff(r, "manual");
                else w.returnRobot(r);
            }
        }
        if (ui.clearTrail) {
            robotTrail.clear();
            ballTrail.clear();
            nextTrail = 0;
        }
        ui.rebuild = ui.kickoff = ui.neutralBall = ui.clearTrail = false;
        ui.toggleOut = ui.toggleSlot = -1;
        ui.goalFor = -1;
        applySettings(w, ui);

        // マウス操作: ロボットの上で押すと、その場でつかんで動かせる。離すとそこへ置く。
        // ロボットのいない所を押すと、ボールがそこへ移る。押したまま引いて離すと、引いた向きと逆へ転がる
        // （引いた長さが長いほど速い）。ほとんど引かずに離せば置くだけ。
        Vector2 mpos = GetMousePosition();
        Vec2 mouse = toWorld(mpos);
        bool onField = mpos.x < gWinW - kPanelW && mpos.y < gWinH - kStripH && sliding == 0 && !ui.versionsOpen && !ui.seriesOpen &&
                       !hist.viewingPast();  // 巻き戻して見ている間は、フィールドを触れない
        if (pressed(MOUSE_BUTTON_LEFT) && onField) {
            dragged = nullptr;
            for (Robot& r : w.robots) {
                if (r.onField() && (r.pos - mouse).len() <= r.shape.radius) dragged = &r;
            }
            grabOffset = dragged ? dragged->pos - mouse : Vec2{0, 0};
            movingBall = dragged == nullptr;
            throwFrom = mouse;
        }
        Vec2 throwVel = (throwFrom - mouse) * kThrowGain;  // 離したときにボールに与える速さ（引いた向きと逆）
        if (throwVel.len() > kThrowMax) throwVel = throwVel * (kThrowMax / throwVel.len());
        bool throwing = movingBall && (mouse - throwFrom).len() >= kThrowMinDrag;
        if (movingBall && IsMouseButtonReleased(MOUSE_BUTTON_LEFT) && throwing) w.ball.vel = throwVel;
        if (movingBall) w.ball_free = true;  // 置いた・投げたボールは、ロボットに触れるまで摩擦なし（摩擦なしモードのとき）
        // 練習モード: 白線の外の機体を（引かずに）クリックしたら、内側の一番近い所へ戻す
        if (dragged && ui.practice && IsMouseButtonReleased(MOUSE_BUTTON_LEFT) && (mouse - throwFrom).len() < kThrowMinDrag &&
            w.outsideLines(*dragged))
            w.bringInside(*dragged);
        if (!IsMouseButtonDown(MOUSE_BUTTON_LEFT)) {
            dragged = nullptr;
            movingBall = false;
        }
        if (dragged && !dragged->onField()) dragged = nullptr;  // つかんだまま退場になった
        // 持ち上げている間は、ボールにもほかのロボットにも触れない（World 側で held を見ている）
        for (Robot& r : w.robots) r.held = (&r == dragged);
        if (dragged) {
            dragged->pos = mouse + grabOffset;
            dragged->vel = {0, 0};
        }
        if (movingBall) w.placeBall(throwFrom);  // 引いている間、ボールは置いた位置で止めておく（壁の外を指したら壁の内側に）

        if (!ui.paused) pending += std::min((double)GetFrameTime(), 0.05) * ui.speed;
        else if (ui.stepAmount > 0) pending += ui.stepAmount;
        ui.stepAmount = 0;
        while (pending >= dt) {
            w.step(dt);
            recordTrail();
            recordHistory();
            pending -= dt;
        }
        if (ui.paused) w.refreshSensors();  // 止めている間に手で動かしても、白線の反応の表示をその位置に合わせる

        // 巻き戻して見ているときは、描く間だけ前の位置に置き換える（描き終わったら元に戻す。世界は進めない）
        struct Saved { Vec2 pos; double theta, penalty; bool disabled; };
        std::vector<Saved> saved;
        Vec2 savedBall = w.ball.pos;
        const HistoryFrame* past = hist.viewingPast() ? hist.shown() : nullptr;
        if (past && past->robots.size() != w.robots.size()) past = nullptr;
        if (past) {
            for (size_t i = 0; i < w.robots.size(); i++) {
                Robot& r = w.robots[i];
                saved.push_back({r.pos, r.theta, r.penalty_left, r.disabled});
                r.pos = past->robots[i].pos;
                r.theta = past->robots[i].theta;
                r.penalty_left = 0;
                r.disabled = !past->robots[i].shown;
            }
            w.ball.pos = past->ball;
        }
        BeginDrawing();
        ClearBackground({16, 16, 18, 255});
        BeginMode2D(Camera2D{{0, 0}, {0, 0}, 0, gUi});  // 画面の大きさの倍率で拡大して描く
        drawField(w);
        if (ui.practice && ui.trailOn) {
            drawTrail(ballTrail, Fade(ORANGE, 0.8f));
            drawTrail(robotTrail, Fade(SKYBLUE, 0.9f));
        }
        // カメラの視野のスライダーを動かしている間は、視野の範囲を描く
        BeginScissorMode(0, 0, (int)((gWinW - kPanelW) * gUi), (int)((gWinH - kStripH) * gUi));  // 帯や右の欄にはみ出さないように
        // 視野: 帯の 5 段目で入にした機体・カメラを強調表示。視野角のスライダーを動かしている間は、ほかの機体も薄く描く
        drawCameraViews(w, 0, ui.showFrontCam, sliding == 134);  // 形を編集で視野角を動かしている間は、全機体の範囲を薄く出す
        drawCameraViews(w, 1, ui.showBackCam, sliding == 135);
        EndScissorMode();
        for (const Robot& r : w.robots)
            if (r.onField()) drawRobot(w, r);
        // つかんでいるロボットに白い輪を出す
        if (dragged) {
            float r = px(dragged->shape.radius) + 5;
            DrawRing(toScreen(dragged->pos), r, r + 4, 0, 360, 48, RAYWHITE);
        }
        // 転がす向きと速さの矢印
        if (throwing) {
            DrawLineEx(toScreen(throwFrom), toScreen(mouse), 1.5f, Fade(RAYWHITE, 0.6f));  // 引っぱっているゴムひも
            Vector2 a = toScreen(throwFrom), b = toScreen(throwFrom + throwVel * (1.0 / kThrowGain));
            DrawLineEx(a, b, 3, ORANGE);
            Vec2 dir = throwVel * (1.0 / throwVel.len());
            Vec2 side{-dir.y, dir.x};
            Vec2 tip = throwFrom + throwVel * (1.0 / kThrowGain);
            DrawTriangle(toScreen(tip), toScreen(tip - dir * 0.04 - side * 0.025), toScreen(tip - dir * 0.04 + side * 0.025), ORANGE);
            DrawTriangle(toScreen(tip), toScreen(tip - dir * 0.04 + side * 0.025), toScreen(tip - dir * 0.04 - side * 0.025), ORANGE);
            // 壁が無ければ止まるまでに転がる距離（速さ² ÷ (2 × ボール減速)）も出す
            double v = throwVel.len();
            if (w.p.ball_friction > 0 && !w.ball_frictionless)
                text(TextFormat(L("%.2f m/s（約 %.1f m）", "%.2f m/s (~%.1f m)"), v, v * v / (2 * w.p.ball_friction)), b.x + 10, b.y - 10, 16, ORANGE);
            else
                text(TextFormat("%.2f m/s", v), b.x + 10, b.y - 10, 16, ORANGE);
        }
        // ボールの周りの薄い輪（ハロー）。小さいボールを見失わないように
        DrawCircleV(toScreen(w.ball.pos), px(w.p.ball_radius) * 2.4f, Fade(ORANGE, 0.16f));
        DrawCircleV(toScreen(w.ball.pos), px(w.p.ball_radius) * 1.6f, Fade(ORANGE, 0.22f));
        DrawCircleV(toScreen(w.ball.pos), px(w.p.ball_radius), ORANGE);
        // 摩擦なしで転がっている間は、ボールの外側に水色の輪を出す
        if (w.ball_frictionless && w.ball_free && !w.ball_fixed)
            DrawRing(toScreen(w.ball.pos), px(w.p.ball_radius) + 2, px(w.p.ball_radius) + 5, 0, 360, 24, SKYBLUE);
        if (w.ball_fixed) DrawCircleLinesV(toScreen(w.ball.pos), px(w.p.ball_radius), RED);  // 固定中だけ赤い縁
        // 直近の自動判定（プッシング / マルチプルディフェンス）を 3 秒だけ、フィールドの左上に出す
        if (!ui.practice && w.time - w.last_call_time < 3.0) {
            const char* call = !std::strcmp(w.last_call, "multiple defense") ? L("判定: マルチプルディフェンス", "Call: multiple defense")
                               : !std::strcmp(w.last_call, "pushed out") ? L("判定: Pushed out（退場なし）", "Call: pushed out (no penalty)")
                               : !std::strcmp(w.last_call, "pushing") ? L("判定: プッシング", "Call: pushing")
                               : L("判定: プッシング（得点なし）", "Call: pushing (no goal)");
            Vector2 m = MeasureTextEx(gFont, call, 22, gJapanese ? 0.0f : 2.2f);
            DrawRectangleRounded({10, 8, m.x + 20, 32}, 0.3f, 6, Fade(BLACK, 0.75f));
            text(call, 20, 13, 22, ORANGE);
        }
        // 得点のあとの待ち時間: フィールドの真ん中に 3・2・1 と出す
        if (w.restartLeft() > 0) {
            const char* n = TextFormat("%d", (int)std::ceil(w.restartLeft() - 1e-6));
            const float size = 120, cx = (gWinW - kPanelW) / 2.0f, cy = (gWinH - kStripH) / 2.0f;
            Vector2 m = MeasureTextEx(gFont, n, size, 0);
            DrawCircleV({cx, cy}, size * 0.62f, Fade(BLACK, 0.55f));
            text(n, cx - m.x / 2, cy - m.y / 2, size, RAYWHITE);
        }
        // コマ送りモードの案内（フィールドの上の真ん中）
        if (ui.stepMode) {
            const char* s = past ? TextFormat(L("巻き戻して表示中  %.2f 秒前（見るだけ）  ← さらに前 / → いまへ戻す",
                                                "Rewind view  %.2f s ago (view only)  Left: back / Right: forward"),
                                              w.time - past->time)
                                 : TextFormat(L("コマ送りモード  → 1 コマ（0.02 秒） / ← 見るだけの巻き戻し / Shift で 10 コマ / N か SPACE で終わる  %.2f 秒",
                                                "Step mode  Right: 1 frame / Left: rewind view / Shift: x10 / N or SPACE: exit  %.2f s"),
                                              w.time);
            const Vector2 m = MeasureTextEx(gFont, s, 15, gJapanese ? 0.0f : 1.5f);
            const float cx = (gWinW - kPanelW) / 2.0f;
            DrawRectangleRounded({cx - m.x / 2 - 10, 8, m.x + 20, m.y + 10}, 0.3f, 6, Fade(BLACK, 0.65f));
            text(s, cx - m.x / 2, 13, 15, {255, 220, 120, 255});
        }
        drawBuildErrors();
        drawSpeedStrip(w, ui, sliding);
        drawPanel(w, ui);
        drawVersions(ui, sliding);
        drawSeries(ui);
        drawFloatHelp();
        gTypingId = typingAfterFrame(gTypingId, gTypingDrawn);
        gTypingDrawn = false;
        EndMode2D();
        EndDrawing();
        if (past) {
            for (size_t i = 0; i < w.robots.size(); i++) {
                Robot& r = w.robots[i];
                r.pos = saved[i].pos;
                r.theta = saved[i].theta;
                r.penalty_left = saved[i].penalty;
                r.disabled = saved[i].disabled;
            }
            w.ball.pos = savedBall;
        }

        // 起動時に指定された版選びと連続対戦
        if (!gFwBuild.running && !gFwBuild.finished) {
            if (!startPicks.empty()) {
                const StartPick& sp = startPicks.front();
                AirVersion v{sp.ref, sp.ref, true};
                if (sp.kind == Start::Brain) choosePlugin(ui, sp.team, sp.role, sp.ref);
                else if (sp.kind == Start::Team) loadTeam(ui, sp.team, sp.ref);
                else if (ui.brain[sp.team] == Brain::Plugin && !ui.plugin[sp.team][sp.role].empty())
                    chooseBrainPick(ui, sp.team, sp.role, &v);  // 差し込んだ頭脳の版
                else choosePick(ui, sp.team, sp.role, &v);
                startPicks.erase(startPicks.begin());
            } else if (startSeries) {
                startSeries = false;
                gSeries.start(ui, ui.seriesMatches, ui.seriesMinutes * 60, teamName(ui, 0), teamName(ui, 1));
                ensureGlyphs(gSeries.aName + gSeries.bName);
            }
        }
        // 画面の保存は、版のビルドや連続対戦が終わってから
        bool settled = !gFwBuild.running && !gFwBuild.finished && startPicks.empty() && !startSeries && !gSeries.running;
        if (!shotFile.empty() && settled && ++frames == 3) {
            Image img = LoadImageFromScreen();
            ExportImage(img, shotFile.c_str());
            UnloadImage(img);
            break;
        }
        if (gUpdate.state == SelfUpdate::Ready) break;  // 更新して作り直せたら、開き直す
    }
    CloseWindow();
    if (gUpdate.state == SelfUpdate::Ready) restartSimulator(argc, argv);
    return 0;
}
