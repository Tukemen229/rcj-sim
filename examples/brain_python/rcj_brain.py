"""rcj-sim と Python の頭脳をつなぐ部品。このファイルを自分の頭脳と同じフォルダに置いて使う。

    import rcj_brain

    def setup(info):        # ロボットを置いたときに 1 回
        ...
    def loop(s, out):       # 1 コマ（1 ms）ごと。s はセンサー、out に指令を書く
        out.motor = [...]

    rcj_brain.run(setup, loop, name="My Brain")

シミュレーターとのやり取り（標準入出力の 1 行ずつの JSON）はこの部品が受け持つ。
print() で出した文は、シミュレーターのターミナルにそのまま出る（やり取りの邪魔にはならない）。
値の意味は docs/brain-process.md。角度は正面 0 度・時計回りがプラス、距離は m。
"""

import json
import sys
from types import SimpleNamespace


class Command:
    """頭脳からの指令。loop() の前に、毎回 0 に戻してある。"""

    def __init__(self, wheels):
        self.motor = [0.0] * wheels  # -255〜255。プラスでロボットを時計回りに回す向きに地面を蹴る
        self.kick = False            # True にしたコマでキッカーを作動させる
        self.dribble = False         # True のあいだドリブラーを回す
        self.state = -1              # 画面に出す状態の番号（自由に使ってよい）


def run(setup, loop, name=None):
    """シミュレーターから送られてくる値を読み、setup() と loop() を呼び続ける。入力が終わったら戻る。"""
    # やり取りは、PC の設定に関係なく UTF-8（日本語の Windows は、何もしないと別の文字の形になる）
    sys.stdin.reconfigure(encoding="utf-8")
    sys.stdout.reconfigure(encoding="utf-8")
    out = sys.stdout
    # print() の文が、やり取りの行と混ざらないように、ターミナル（標準エラー出力）へ回す
    sys.stdout = sys.stderr
    info = None
    for line in sys.stdin:
        msg = json.loads(line)
        if msg.get("type") == "setup":
            info = SimpleNamespace(**msg)
            setup(info)
            reply = {"name": name(info) if callable(name) else (name or "")}
        else:
            cmd = Command(len(info.wheel_angle_deg) if info else 4)
            loop(SimpleNamespace(**msg), cmd)
            reply = {
                "motor": [float(m) for m in cmd.motor],
                "kick": bool(cmd.kick),
                "dribble": bool(cmd.dribble),
                "state": int(cmd.state),
            }
        out.write(json.dumps(reply, ensure_ascii=False) + "\n")
        out.flush()
