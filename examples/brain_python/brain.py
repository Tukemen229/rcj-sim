"""Python で書いた頭脳のお手本（アタッカーとディフェンスの両方）。examples/brain/brain.cpp と同じ動き。

シミュレーターの「機体の設定変更 [E]」の窓で、差し込みのチームの「Python など」からこのファイルを選ぶと動く。
自分のチームの頭脳を作るときは、このフォルダ（rcj_brain.py も一緒に）をコピーして始めるとよい。
"""

import math

import rcj_brain

robot = None  # 置かれたときに教えてもらった、自分の役割や車輪の位置


def wrap180(deg):
    return (deg + 180.0) % 360.0 - 180.0


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


def drive(out, angle, speed, turn):
    """angle の方向へ speed で進み、turn だけ旋回する（オムニホイール）"""
    out.motor = [math.sin(math.radians(angle - w)) * speed + turn for w in robot.wheel_angle_deg]


def keep_heading(s):
    """正面（相手ゴールの方向）を向き続けるための旋回量"""
    return clamp(-1.5 * s.heading_deg, -60, 60)


def attacker(s, out):
    """ボールの後ろへ回り込み、捉えたら相手ゴールへ運んで蹴る"""
    turn = keep_heading(s)
    if any(s.line):  # 白線を踏んだら、フィールドの中央へ戻る
        own, opp = math.radians(s.own_goal_angle), math.radians(s.opp_goal_angle)
        f = math.cos(own) * s.own_goal_dist + math.cos(opp) * s.opp_goal_dist
        r = math.sin(own) * s.own_goal_dist + math.sin(opp) * s.opp_goal_dist
        out.state = 3
        return drive(out, math.degrees(math.atan2(r, f)), 160, turn)
    if not s.ball_found:
        out.state = 0
        return drive(out, 0, 0, turn)
    if s.ball_caught:
        out.state = 2
        goal = wrap180(s.opp_goal_angle)
        drive(out, goal, 200, turn)
        out.kick = s.kick_ready and abs(goal) < 12
        return
    # 近いほどボールの方向より大きく外へふくらんで、後ろへ回り込む
    out.state = 1
    ball = wrap180(s.ball_angle)
    offset = 0 if abs(ball) < 15 else 70 * clamp((s.ball_strength - 25) / 45.0, 0, 1)
    drive(out, ball + (offset if ball > 0 else -offset), 170, turn)


def defender(s, out):
    """自ゴールの前に立ち、ボールのある側へ横に動く"""
    stand, side = 0.36, 0.22
    g = math.radians(s.own_goal_angle)
    front, right = -math.cos(g) * s.own_goal_dist, -math.sin(g) * s.own_goal_dist  # ゴールから見た自分の位置
    target = clamp(right + 0.5 * math.sin(math.radians(s.ball_angle)), -side, side) if s.ball_found else 0
    ef, er = stand - front, target - right
    err = math.hypot(ef, er)
    out.state = 1 if s.ball_found else 0
    drive(out, math.degrees(math.atan2(er, ef)), 0 if err < 0.01 else min(220, err * 900), keep_heading(s))
    out.kick = s.ball_caught and s.kick_ready


def setup(info):
    global robot
    robot = info


def loop(s, out):
    if robot.role == "defender":
        defender(s, out)
    else:
        attacker(s, out)


rcj_brain.run(setup, loop, name=lambda info: "Python Defender" if info.role == "defender" else "Python Attacker")
