"""Stars in the left strip with the fixed loop. Run directly only: python star_test2.py"""
import numpy as np
from star_test import star


def main():
    from plotter import Plotter
    from drawing import plan
    from probe2 import WRIST_TL
    tests = [("pieces-1", (-52, 30), 0.008), ("pieces-2", (-52, 0), 0.008), ("continuous", (-52, -30), None)]
    pl = Plotter(); pl.closed_loop = True; pl.lift = 0.020
    try:
        pl.start(); pl.arm.set_torque_limit(4, WRIST_TL)
        for name, (u, v), seg in tests:
            rows = []
            for p in plan([star(u, v)], seg_len=seg):
                pl.log = []; pl.stroke(p); rows += pl.log
            L = np.array(rows); tgt, act = L[:, 0:3], L[:, 6:9]
            zp = np.array([pl.z_paper(x, y) for x, y in tgt[:, :2]])
            down = np.abs(tgt[:, 2] - (zp - pl.press)) < 0.0007
            ex = (act[down, 0] - tgt[down, 0]) * 1000; ey = (act[down, 1] - tgt[down, 1]) * 1000
            print(f"{name}: radial rms {np.sqrt((ex**2).mean()):.2f}  tangential rms {np.sqrt((ey**2).mean()):.2f}  max {np.hypot(ex, ey).max():.2f} mm", flush=True)
            np.save(f"star2_{name}.npy", L)
        pl.log = None
        pl.line_to([0.29, 0.0, pl.z_paper(0.29, 0) + 0.04], 0.05)
    finally:
        pl.arm.restore_gains(); pl.close()


if __name__ == "__main__":
    main()
