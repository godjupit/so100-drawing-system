"""More detailed houses (mm, centred, up = away from robot), sized for the ~2.2 mm line of the
12-21 calibration (details >= 7 mm). Module level = functions only (safe to import).
  house2: roof with eaves, chimney, round attic window, door + knob, window with cross panes
  house3: house2 + ground line, tree, sun with rays
go.py draws them x1.5 by default (DEMO_SCALE).
"""
import numpy as np

SLOPE = 22 / 30          # roof: apex (0, 26), eaves (+-30, 4)


def _circle(cx, cy, r, n=48):
    t = np.linspace(0, 2 * np.pi, n + 1)
    return np.c_[cx + r * np.cos(t), cy + r * np.sin(t)]


def _roof_v(u):
    return 26 - abs(u) * SLOPE


def house2_paths():
    roof = [(-30, 4), (0, 26), (30, 4), (-30, 4)]
    body = [(-24, 4), (-24, -26), (24, -26), (24, 4)]
    chimney = [(12, _roof_v(12)), (12, 25), (19, 25), (19, _roof_v(19))]
    door = [(4, -26), (4, -6), (16, -6), (16, -26)]
    knob = [(13, -16.5), (13, -15.5)]
    window = [(-19, -16), (-5, -16), (-5, -2), (-19, -2), (-19, -16)]
    pane_v = [(-12, -16), (-12, -2)]
    pane_h = [(-19, -9), (-5, -9)]
    paths = [roof, body, chimney, door, knob, window, pane_v, pane_h]
    return [np.array(p, float) for p in paths] + [_circle(0, 12, 4)]


def house3_paths():
    roof = [(-30, 4), (0, 26), (30, 4), (-30, 4)]
    walls = [[(-24, 4), (-24, -26)], [(24, 4), (24, -26)]]
    ground = [(-38, -26), (38, -26)]
    chimney = [(12, _roof_v(12)), (12, 25), (19, 25), (19, _roof_v(19))]
    door = [(4, -26), (4, -6), (16, -6), (16, -26)]
    knob = [(13, -16.5), (13, -15.5)]
    window = [(-19, -16), (-5, -16), (-5, -2), (-19, -2), (-19, -16)]
    panes = [[(-12, -16), (-12, -2)], [(-19, -9), (-5, -9)]]
    trunk = [(33, -26), (33, -15)]
    paths = [roof, *walls, ground, chimney, door, knob, window, *panes, trunk]
    out = [np.array(p, float) for p in paths]
    out += [_circle(0, 12, 4), _circle(33, -10, 5)]
    sun = (-29, 20)
    out.append(_circle(*sun, 4.5))
    for k in range(8):
        a = np.radians(45 * k)
        d = np.array([np.cos(a), np.sin(a)])
        out.append(np.array([sun + 6.5 * d, sun + 10 * d]))   # 3.5 mm (x1.5 = 5 mm): 2.5 mm rays blotted
    return out
