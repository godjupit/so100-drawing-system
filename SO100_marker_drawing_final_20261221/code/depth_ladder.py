"""Depth ladder: N short dashes (along y), each pressed 2 mm deeper than the previous,
stacked along x (dash 1 = nearest the robot, shallowest). The user reports which dash
first shows ink -> true paper height at that spot. Runs the arm when executed;
finishes at the folded rest pose with joints 1-5 released (gripper keeps holding).
Usage: python depth_ladder.py [x0] [y0] [z_first] [n]"""
import sys
import time
import numpy as np

if __name__ == "__main__":
    from plotter import Plotter
    from arm import SafetyStop
    from probe2 import WRIST_TL
    x0 = float(sys.argv[1]) if len(sys.argv) > 1 else 0.172
    y0 = float(sys.argv[2]) if len(sys.argv) > 2 else 0.0
    z_first = float(sys.argv[3]) if len(sys.argv) > 3 else -0.046
    n = int(sys.argv[4]) if len(sys.argv) > 4 else 10
    dz = float(sys.argv[5]) if len(sys.argv) > 5 else 0.002
    dx, half = 0.004, 0.004
    REST = {1: 2052, 2: 1214, 3: 2859, 4: 904, 5: 1130}

    pl = Plotter()
    pl.closed_loop = True
    pl.I = None
    pl.lift = 0.015
    pl.plane = {"a": z_first - 0.0085, "b": 0.0, "c": 0.0}   # travel height = plane + lift = z_first + 6.5 mm
    pl.surface = None
    rows = []
    try:
        pl.start()
        pl.arm.set_torque_limit(4, WRIST_TL)
        for k in range(n):
            x = x0 + k * dx
            z = z_first - k * dz
            pl.stroke([(x, y0 - half), (x, y0 + half)], z_override=z)
            act = pl.actual_pen()
            rows.append((k + 1, x, z, act))
            print(f"dash {k+1:2d}: x={x:.3f} cmd z={z:+.4f}   (FK after pen-up {act.round(4)})", flush=True)
        pl.line_to([pl.pos[0], pl.pos[1], z_first + 0.006], 0.03)
        pl.arm.set_torque_limit(4, 1000)
        pl.arm.restore_gains()
        pl.arm.move(REST, max_speed=250)
        time.sleep(0.8)
        pl.arm.disable([1, 2, 3, 4, 5])
        print("at rest, joints 1-5 released; temps", pl.arm.read_temp())
    except SafetyStop as e:
        print("SAFETY STOP", e)
    finally:
        pl.close()
