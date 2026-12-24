# 自分のチームの頭脳を差し込む

rcj-sim には、どのチームでも自分のロボットのプログラム（頭脳）を差し込める。
シミュレーターは「いまセンサーに何が見えているか」を頭脳に渡し、頭脳は「モーターをどう回すか」を返す。やり取りはこれだけ。

## いちばん早い始め方
1. `examples/brain/` をフォルダごと好きな場所へコピーする（例: `~/my_team/sim_brain/`）。
2. `rcj_sim` を起動し、「機体の設定変更 [E]」で窓を開く。
3. 青か黄の左のボタンを押して「差し込み」にする。
4. アタッカー・ディフェンスの欄の「C/C++ のフォルダ」を押して、コピーしたフォルダを選ぶ。シミュレーターがビルドしてから読み込む。
5. `brain.cpp` を書き換えて保存したら「再ビルド [U]」。作り直して最初からやり直す。

ビルドに失敗したときは、フィールドの左下にエラーが出る（全文はターミナル）。そのあいだは前の版のまま動く。

起動するときに指定することもできる。
```
./build/rcj_sim --brain yellow attack ~/my_team/sim_brain --brain yellow defence ~/my_team/sim_brain
./build/rcj_headless 60 1 2 2 ~/my_team/sim_brain sample   # 画面なしで 60 秒。青 = 差し込んだ頭脳、黄 = お手本
```

## 同じフォルダの、別のブランチ・コミット同士で対戦する
頭脳のフォルダ（ファイルなら、それがあるフォルダ）が git で管理されていれば、ブランチやコミットごとの版を選べる。
1. 「機体の設定変更 [E]」で頭脳を差し込むと、フォルダのボタンの右に「いま ▼」が出る。
2. 押すと版の一覧が出る（黄色の「ブランチ ○○」と、新しい順のコミット）。いちばん上の「いまのファイル」は、保存していない変更も含めた、フォルダのいまの中身。
3. 青と黄（アタッカーとディフェンスでも）に、別の版を選ぶ。そのまま「連続対戦 [S]」で強さを比べられる。

選んだ版は git から `build/brain_versions/` に取り出してビルドするので、自分のフォルダの中身や、いま選んでいるブランチは変わらない。
ブランチを選んでいるときに「再ビルド [U]」を押すと、そのブランチのいちばん新しいコミットを取り出し直す。

起動するときに指定することもできる（画面なしは「場所@版」）。
```
./build/rcj_sim --brain blue attack ~/my_team/sim_brain --pick blue attack new_idea
./build/rcj_headless 60 1 2 2 ~/my_team/sim_brain@new_idea ~/my_team/sim_brain@main
```

共有ライブラリにせず、Python などのふつうのプログラムとして動かすこともできる（[brain-process.md](brain-process.md)）。

頭脳とロボットの形（直径・車輪・ラインセンサーなど）は、チームの設定ファイルにまとめて書いておける（[team-file.md](team-file.md)）。

## 約束（`include/rcj_brain.h`）
頭脳は共有ライブラリ（Mac は `.dylib`、Linux は `.so`、Windows は `.dll`）にして、次の関数を公開する。
Arduino の `setup()` / `loop()` と同じ形にしてある。

| 関数 | いつ呼ばれるか |
| --- | --- |
| `rcj_setup(const RcjRobotInfo*)` | ロボットを置いたときに 1 回。自ゴールの色、役割（アタッカー / ディフェンス）、車輪とラインセンサーの位置が届く |
| `rcj_loop(const RcjSensors*, RcjCommand*)` | シミュレーションの 1 コマごと（1 ms）。センサーの値を見て、モーターの値などを書く |
| `rcj_name()`（無くてもよい） | 画面に出す名前。無ければファイル名 |

- 共有ライブラリはロボット 1 台ごとに別々に読み込むので、グローバル変数を使ってもほかの台と混ざらない。
- 1 つのライブラリでアタッカーとディフェンスの両方を作ってもよい（`RcjRobotInfo::role` で分ける。お手本はこの形）。
  別々のフォルダにしてもよい。

### 角度・符号の約束
- 角度は、ロボットの正面が 0 度、時計回りがプラス（右 = 90、後ろ = 180、左 = 270）。距離は m、時間は ms。
- `motor[i]` は `wheel_angle_deg[i]` の位置の車輪（既定は 45, 135, 225, 315 度の 4 輪。チームの設定ファイルで変えられる）。
  プラスで、上から見てロボットを時計回りに回す向きに地面を蹴る。4 つともプラスなら、その場で右に旋回する。
  自分のロボットの配線と向きが違うときは、頭脳の中で符号や順番を入れ替える。
- `heading_deg` は、置いたときの向きを 0 とするコンパスの値（-180〜180）。

### センサー
| 項目 | 中身 |
| --- | --- |
| `ball_found`, `ball_angle`, `ball_strength` | IR ボールセンサー。強さは近いほど大きい（0〜255） |
| `line[i]` | リング状ラインセンサー（既定は 32 個。個数は `RcjRobotInfo::line_count`）。白線の上なら 1 |
| `ball_caught` | 正面の保持センサー |
| `kick_ready` | キッカーの充電が済んでいる |
| `own_goal_*`, `opp_goal_*` | 全方位カメラから見たゴールの方向と距離 |
| `cam_ball_*` | 前カメラに映ったボール（正面の近くだけ） |
| `front_goal_*`, `back_goal_*` | 前・後ろカメラに映ったゴール（ほかのロボットの陰は映らない） |

自分のロボットに無いセンサーは使わなければよい。

## 自分の CMakeLists.txt
```cmake
cmake_minimum_required(VERSION 3.16)
project(my_brain LANGUAGES CXX)
if(NOT RCJ_SIM_DIR)
    set(RCJ_SIM_DIR /path/to/rcj-sim)   # シミュレーターがビルドするときは自動で渡される
endif()
include(${RCJ_SIM_DIR}/cmake/RcjBrain.cmake)
rcj_add_brain(my_brain src/brain.cpp src/motor.cpp)   # ファイルはいくつ並べてもよい
```
シミュレーターはこのフォルダを `build/brains/<フォルダ名>-<番号>/` でビルドする。自分のフォルダには何も書き込まない。
別の方法で共有ライブラリを作ったときは、窓の「Python など」でそのファイルを直接選べる（その場合、再ビルドは自分で行う）。

## 実機のプログラムを動かすには
実機のコードは、センサーを読むところ・モーターを回すところが基板ごとに違う。次のように分けておくと、
同じ判断の部分（どちらへ動くか）を実機とシミュレーターで使い回せる。

```cpp
// 判断の部分（実機とシミュレーターで共通）
void think(const Inputs& in, Outputs& out);

// シミュレーター用（rcj_brain.h で受け取る）
RCJ_EXPORT void rcj_loop(const RcjSensors* s, RcjCommand* c) {
    Inputs in = fromSim(s);
    Outputs out;
    think(in, out);
    toSim(out, c);
}
```

実機のプログラムを 1 行も書き換えずに動かすこともできる。Arduino の代役はシミュレーターが用意しているので、
自分の基板の約束（どの Serial にどんなバイトが届くか、モーターのピンなど）を「つなぎ役」に書くだけでよい。
書き方は [firmware-bridge.md](firmware-bridge.md)、お手本は `examples/firmware/`。
