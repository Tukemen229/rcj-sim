# 別のプログラムとして動く頭脳（Python など）

頭脳を共有ライブラリにしなくても、ふつうのプログラムとして動かせる。
シミュレーターはそのプログラムを起動し、標準入力と標準出力で 1 行ずつ JSON をやり取りする。
どの言語で書いてもよい（Python、JavaScript、Rust、…）。

## Python で始める
1. `examples/brain_python/` をフォルダごとコピーする（`rcj_brain.py` も一緒に）。
2. `rcj_sim` の「機体の設定変更 [E]」の窓で、チームを「差し込み」にし、「Python など」から `brain.py` を選ぶ。
3. `brain.py` を書き換えて保存したら、「最初から [R]」でやり直す（ビルドは要らない。毎回起動し直す）。

`rcj_brain.py` がやり取りを受け持つので、Arduino と同じように `setup()` と `loop()` を書くだけでよい。
```python
import rcj_brain

def setup(info):            # ロボットを置いたときに 1 回
    global robot
    robot = info            # info.role は "attacker" か "defender"、info.wheel_angle_deg は車輪の位置

def loop(s, out):           # 1 コマ（1 ms）ごと
    if s.ball_found:
        ...
    out.motor = [100, 100, -100, -100]

rcj_brain.run(setup, loop, name="My Brain")
```
- `print()` で出した文は、シミュレーターのターミナルに出る（やり取りの邪魔にはならない）。
- 使う Python は `python3`（Windows は `python`）。別のものを使うときは、環境変数 `RCJ_PYTHON` に書く。
- 起動にかかる時間は 10 秒まで、1 コマの返事は 2 秒まで待つ。それより遅いと、そのロボットは止まる（理由はターミナルに出る）。

チームの設定ファイルでは次のように書く（[team-file.md](team-file.md)）。
```
brain = ../brain_python/brain.py           # .py は Python で動かす
brain = run: node my_brain.js              # 「run:」のあとは、どんなコマンドでも（設定ファイルのフォルダで動かす）
```
`run:` のチームは、画面の「書き出す」「保存」で別のフォルダに書けない（コマンドが動かなくなるため）。同じフォルダに保存する。

## やり取りの形
1 行に 1 つの JSON。シミュレーターが送り、頭脳が 1 行で返事をする。

### 準備（最初に 1 回）
```json
{"type":"setup","api":1,"own_goal_blue":1,"role":"attacker","robot_radius":0.11,
 "wheel_angle_deg":[45,135,225,315],"line_angle_deg":[0,11.25,22.5,...]}
```
返事: `{"name":"My Brain"}`（名前は空でもよい。返事をするまで試合は始まらない）

### 1 コマごと
```json
{"type":"sensors","time_ms":1234,"ball_found":1,"ball_angle":30,"ball_strength":45,"heading_deg":-2.5,
 "line":[0,0,1,...],"ball_caught":0,"kick_ready":1,
 "own_goal_angle":180,"own_goal_dist":0.8,"opp_goal_angle":0,"opp_goal_dist":1.4,
 "cam_ball_seen":1,"cam_ball_angle":12,"cam_ball_dist":0.4,
 "front_goal_seen":1,"front_goal_angle":-3,"front_goal_width_deg":20,"back_goal_seen":1,"back_goal_angle":178}
```
返事: `{"motor":[100,100,-100,-100],"kick":false,"dribble":false,"state":1}`

値の意味は共有ライブラリの頭脳と同じ（[brain-plugin.md](brain-plugin.md) の表）。
- 角度は正面 0 度・時計回りがプラス、距離は m。
- `motor` は `wheel_angle_deg` と同じ順・同じ数。プラスで、上から見てロボットを時計回りに回す向きに地面を蹴る。
- 返事で書かなかった項目は 0（`state` は -1）。`{` で始まらない行は、ターミナルに出して読み飛ばす。
- 試合が終わると標準入力が閉じられる。そこでプログラムを終わらせる（終わらなければ止められる）。

ロボット 1 台ごとに別々のプログラムが起動するので、グローバル変数を使ってもほかの台と混ざらない。
