"""Make a synthetic g3ar flight recording (.g3r) to test the core on the PC with g3ar_replay.

Take off, fly a 60 m circle at 10 m, drop three gates using the goggles' 5-way menu on lap 1 (plus a
stray gate undone through the menu), fly laps 2-4 (faster each time, so the best lap and its ghost
change), then spawn the centipede and hover at its loop's centre (crosshair kills) before flying the
loop itself (fly-through kills).
The gimbal yaw has an arbitrary 40 deg zero and GPS gets 0.4 m of noise, as on the real drone.

    python synth_flight.py out.g3r
"""
import math
import random
import sys

random.seed(7)
R_LOOP, CEN = 30.0, (30.0, 0.0)  # course circle: centre 30 m north, radius 30, starts at the origin
GYRO_ZERO = math.radians(40)
lines = ["# g3ar flight v1 f 814 delay 80 bench 0 posfilter 1"]
t = 0.0
state = {"n": 0.0, "e": 0.0, "h": 0.0, "hdg": 0.0, "pitch": 0.0}


def emit(vn, ve, vd):
    s = state
    y2, p2 = (s["hdg"] - GYRO_ZERO) / 2, s["pitch"] / 2  # yaw then pitch (nose up positive)
    lines.append("G %.3f %.5f %.5f %.5f %.5f" % (t, math.cos(y2) * math.cos(p2), -math.sin(y2) * math.sin(p2),
                                                  math.cos(y2) * math.sin(p2), math.sin(y2) * math.cos(p2)))
    nn = s["n"] + random.gauss(0, 0.4)
    ee = s["e"] + random.gauss(0, 0.4)
    lines.append("F %.3f %.2f %.2f %.1f %.1f %.1f %.1f %.1f 0.0" % (
        t, nn, ee, s["h"], vn, ve, vd, math.degrees(s["hdg"]) % 360))


def step(n, e, h, hdg):
    global t
    vn, ve, vd = (n - state["n"]) / 0.1, (e - state["e"]) / 0.1, -(h - state["h"]) / 0.1
    t += 0.1
    state.update(n=n, e=e, h=h, hdg=hdg)
    emit(vn, ve, vd)


def tap(key, dt=0.02):
    lines.append("M %.3f key %s 1" % (t + dt, key))
    lines.append("M %.3f key %s 0" % (t + dt + 0.04, key))


def menu_drop():  # push 5D left to open menu, then press centre OK on item 0 (DROP HERE)
    lines.append("M %.3f key left 1" % (t + 0.01))
    lines.append("M %.3f key left 0" % (t + 0.04))
    lines.append("M %.3f key ok 1" % (t + 0.06))
    lines.append("M %.3f key ok 0" % (t + 0.09))


def hover(sec, hdg=None):
    for _ in range(int(sec * 10)):
        step(state["n"], state["e"], state["h"], state["hdg"] if hdg is None else hdg)


def climb(to_h, sec):
    h0 = state["h"]
    for i in range(int(sec * 10)):
        step(state["n"], state["e"], h0 + (to_h - h0) * (i + 1) / (sec * 10), state["hdg"])


def fly_to(n, e, h, speed):
    d = math.hypot(n - state["n"], e - state["e"])
    hdg = math.atan2(e - state["e"], n - state["n"])
    steps = max(1, int(d / speed * 10))
    n0, e0, h0 = state["n"], state["e"], state["h"]
    for i in range(steps):
        u = (i + 1) / steps
        step(n0 + (n - n0) * u, e0 + (e - e0) * u, h0 + (h - h0) * u, hdg)


def circle_lap(speed, drops=()):
    """one lap anticlockwise seen from above (n=x, e=y): start at angle pi (the origin)"""
    steps = int(2 * math.pi * R_LOOP / speed * 10)
    for i in range(steps):
        a = math.pi + 2 * math.pi * (i + 1) / steps
        n, e = CEN[0] + R_LOOP * math.cos(a), CEN[1] + R_LOOP * math.sin(a)
        hdg = a + math.pi / 2  # tangent
        step(n, e, 10.0, hdg)
        for frac in drops:
            if i == int(frac * steps):
                menu_drop()


emit(0, 0, 0)
lines.append("M %.3f key have up down left right ok back" % (t + 0.01))
hover(3, 0)
climb(10, 4)
# test 5-way menu: open, cycle gate size 4 -> 6 -> 4, drop + undo a stray gate, close
lines.append("M %.3f key left 1" % (t + 0.01))
lines.append("M %.3f key left 0" % (t + 0.04))
hover(0.3)
tap("down", 0.01)  # DROP 15 M
tap("down", 0.02)  # UNDO GATE
tap("down", 0.03)  # GATE SIZE
tap("right", 0.04)  # 6 M
tap("left", 0.05)   # back to 4 M
hover(0.3)
tap("back", 0.01)   # close menu
hover(0.3)
menu_drop()         # drop stray gate
hover(0.3)
lines.append("M %.3f undo" % (t + 0.01))  # undo stray gate
hover(0.3)
circle_lap(6, drops=(0.0, 1 / 3, 2 / 3))  # lap 1: drop gates 1, 2, 3 via 5-way menu
for sp in (6, 7.5, 9):                    # laps: 6 m/s, then faster (two new bests)
    circle_lap(sp)
circle_lap(6)                             # one slower lap: not a best
lines.append("M %.3f race" % (t + 0.01))
hover(2)
lines.append("M %.3f bugs" % (t + 0.01))
# where the core puts the loop: 27 m ahead of the camera (CP_R 12 + 15) at the drone's height
hd = state["hdg"]
cn, ce = state["n"] + 27 * math.cos(hd), state["e"] + 27 * math.sin(hd)
fly_to(cn, ce, 10.0, 4)                    # to the loop's centre
for k in range(400):                       # facing the same way, nodding: segments cross the crosshair
    state["pitch"] = math.radians(8) * math.sin(k * 2 * math.pi / 50)
    step(state["n"], state["e"], 10.0, hd)
state["pitch"] = 0.0
for k in range(240):                       # spin slowly: aim at more of the loop
    step(state["n"], state["e"], 10.0, hd + k * 2 * math.pi / 240)
# then fly the loop itself against the bugs' direction for fly-through kills
for k in range(400):
    a = -k * 2 * math.pi / 200
    step(cn + 12 * math.cos(a), ce + 12 * math.sin(a), 10.0 + 2 * math.sin(3 * a), a - math.pi / 2)
hover(3)
climb(0, 5)
hover(2)
open(sys.argv[1], "w", newline="\n").write("\n".join(lines) + "\n")
print("wrote %s: %.0f s" % (sys.argv[1], t))
