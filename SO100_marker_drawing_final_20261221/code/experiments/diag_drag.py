"""Drag diagnostic: 4 short pen-down strokes (+v, -v, +u, -u) in the right margin of the
page, logging wrist roll (ID5) and gripper/jaw (ID6) encoders every cycle. Shows whether the
paper friction twists the jaw/roll (invisible to the joint 1-4 FK the XY loop uses).
Runs the arm when executed (ends at rest).
  python diag_drag.py [tag] [u_mm] [dpress_mm]   u_mm = test column (default 42), dpress -1.5 = 1.5 mm lighter"""
import sys
import time
import json
import numpy as np

if __name__ == "__main__":
    from plotter import Plotter
    from drawing import to_robot, PAN_GAINS
    from probe2 import WRIST_TL
    from rest import go_rest
    from arm import SafetyStop
    from kin import TICK2RAD

    tag = sys.argv[1] if len(sys.argv) > 1 else "d1"
    u0 = float(sys.argv[2]) if len(sys.argv) > 2 else 42.0
    dpress = float(sys.argv[3]) if len(sys.argv) > 3 else 0.0     # mm, negative = lighter
    strokes = {   # mm, u right / v up (away from robot)
        "+v (away)":   [(u0 - 4, -20), (u0 - 4, -5)],
        "-v (toward)": [(u0 + 4, -5), (u0 + 4, -20)],
        "+u (right)":  [(u0 - 6, 5), (u0 + 6, 5)],
        "-u (left)":   [(u0 + 6, 14), (u0 - 6, 14)],
    }
    EXTRA = []

    def actual_pen(self):
        p = self.arm.bus.positions_fast([1, 2, 3, 4, 5, 6])
        q = np.array([p[i] for i in (1, 2, 3, 4)]) * TICK2RAD
        tip = self.ik.fk(q)[0]
        EXTRA.append((p[5], p[6]))
        return tip

    Plotter.actual_pen = actual_pen
    pl = Plotter()
    pl.closed_loop = True
    pl.I = None
    pl.press += dpress / 1000.0
    pl.log = []
    marks = []
    try:
        pl.start()
        pl.arm.set_torque_limit(4, WRIST_TL)
        pl.arm.set_gains(1, **PAN_GAINS)
        for name, s in strokes.items():
            marks.append((name, len(pl.log)))
            pl.stroke(to_robot(np.array(s, float)))
        marks.append(("end", len(pl.log)))
        go_rest(pl)
    except SafetyStop as e:
        print("SAFETY STOP", e)
    finally:
        try:
            pl.arm.restore_gains()
        except Exception:
            pass
        pl.close()

    log = np.array(pl.log)
    ex = np.array(EXTRA[:len(log)], float)
    np.save(f"drag_{tag}.npy", np.c_[log, ex])
    json.dump(marks, open(f"drag_{tag}_marks.json", "w"))
    cal = pl.cal
    zd = pl.z_paper(*pl.center) - pl.press
    print(f"\njaw goal {cal['grip_goal']}  roll goal {cal['roll_ticks']}  pen-down z {zd * 1000:+.1f} mm")
    print(f"{'stroke':12s} {'jaw air':>8s} {'jaw down':>9s} {'d jaw':>6s}  {'roll air':>8s} {'roll down':>9s}  {'FK err mm':>9s}")
    for (name, a), (_, b) in zip(marks[:-1], marks[1:]):
        seg = slice(a, b)
        t, act, e = log[seg, 0:3], log[seg, 6:9], ex[seg]
        down = np.where(t[:, 2] < zd + 0.0003)[0]
        air = np.where(t[:, 2] > zd + 0.008)[0]
        if len(down) < 5 or len(air) < 3:
            print(name, "too few samples"); continue
        mid = down[len(down) // 5: -max(1, len(down) // 5)]
        ja, jd = e[air[-5:], 1].mean(), e[mid, 1].mean()
        ra, rd = e[air[-5:], 0].mean(), e[mid, 0].mean()
        fe = np.sqrt(((act[mid, :2] - t[mid, :2]) ** 2).sum(1)).mean() * 1000
        print(f"{name:12s} {ja:8.1f} {jd:9.1f} {jd - ja:+6.1f}  {ra:8.1f} {rd:9.1f}  {fe:9.2f}")
    print("1 jaw tick ~ 0.15 mm at the pen tip; 1 roll tick ~ 0.03 mm")
