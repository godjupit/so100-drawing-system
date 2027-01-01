"""A/B test on small stars in the left strip. Run directly only: python star_test.py"""
import numpy as np


def star(cx, cy, r=9.0):
    a = np.pi / 2 + np.arange(11) * 4 * np.pi / 5
    return np.c_[cx + r * np.cos(a), cy + r * np.sin(a)]


def main():
    from plotter import Plotter
    from drawing import plan
    from probe2 import WRIST_TL
    from ik import load_cal
    cal = load_cal()
    tests = [("A1 panI0 outer-both", (-52, 30), dict(I=0), None, False),
             ("B  panI3 outer-x-only", (-52, 0), dict(I=3), np.array([0.35, 0.0]), True),
             ("A2 panI0 outer-both", (-52, -30), dict(I=0), None, False)]
    pl = Plotter()
    pl.closed_loop = True
    try:
        pl.start()
        pl.arm.set_torque_limit(4, WRIST_TL)
        for name, (u, v), gains, kixy, no_y_ff in tests:
            pl.arm.set_gains(1, P=32, **gains)
            pl.ki_xy = kixy
            G = Plotter.FF_G.copy()
            if no_y_ff:
                G[1, :] = 0
            pl.FF_G = G
            pl.I = None
            rows = []
            for p in plan([star(u, v)]):
                pl.log = []
                pl.stroke(p)
                rows += pl.log
            L = np.array(rows)
            tgt, act = L[:, 0:3], L[:, 6:9]
            zp = np.array([pl.z_paper(x, y) for x, y in tgt[:, :2]])
            down = np.abs(tgt[:, 2] - (zp - pl.press)) < 0.0007
            ex = (act[down, 0] - tgt[down, 0]) * 1000
            ey = (act[down, 1] - tgt[down, 1]) * 1000
            print(f"{name}: radial rms {np.sqrt((ex**2).mean()):.2f}  tangential rms {np.sqrt((ey**2).mean()):.2f}  max {np.hypot(ex, ey).max():.2f} mm", flush=True)
            np.save(f"star_{name.split()[0]}.npy", L)
        pl.log = None
        pl.line_to([0.29, 0.0, pl.z_paper(0.29, 0) + 0.04], 0.05)
    finally:
        pl.arm.restore_gains()
        pl.close()


if __name__ == "__main__":
    main()
