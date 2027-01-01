"""Pan-servo (ID 1) gain test on r=8 mm circles, closed-loop drawing, encoder logged.
Run directly only:  python gain_test.py"""
import time
import numpy as np


def metrics(rows, c_xy, r):
    L = np.array(rows)
    act = L[:, 6:8]
    d = np.linalg.norm(act - c_xy, axis=1) - r
    k = 7
    sm = np.array([np.convolve(act[:, j], np.ones(k) / k, mode="same") for j in range(2)]).T
    jag = np.linalg.norm(act - sm, axis=1)[k:-k]
    return np.sqrt((d ** 2).mean()) * 1000, np.abs(d).max() * 1000, np.sqrt((jag ** 2).mean()) * 1000


def hold_jitter(pl, n=40):
    p = [pl.arm.bus.positions_fast([1])[1] for _ in range(n) if not time.sleep(0.02)]
    return float(np.std(p)), int(np.ptp(p))


def main():
    from plotter import Plotter
    from drawing import to_robot
    from cat import ellipse
    from probe2 import WRIST_TL
    configs = [("P32 I0", 32, 0, (-52, 40)), ("P32 I3", 32, 3, (-52, 15)),
               ("P32 I8", 32, 8, (-52, -10)), ("P48 I5", 48, 5, (-52, -35))]
    pl = Plotter()
    pl.closed_loop = True
    try:
        pl.start()
        pl.arm.set_torque_limit(4, WRIST_TL)
        for name, P, I, (u, v) in configs:
            pl.arm.set_gains(1, P=P, I=I)
            xy = to_robot(ellipse(u, v, 8, 8, n=64))
            c = to_robot(np.array([[u, v]]))[0]
            pl.travel(*xy[0])
            sd, pp = hold_jitter(pl)
            pl.I = None
            pl.log = []
            pl.stroke(xy)
            zd = pl.z_paper(*c) - pl.press
            down = [r for r in pl.log if abs(r[2] - zd) < 0.0012]
            rr, rm, jg = metrics(down, c, 0.008)
            np.save(f"gain_{name.replace(' ', '_')}.npy", np.array(pl.log))
            print(f"{name}: hold jitter sd {sd:.2f} ticks (p-p {pp})  radial rms {rr:.2f} max {rm:.2f}  jag {jg:.2f} mm", flush=True)
        pl.log = None
        pl.line_to([0.29, 0.0, pl.z_paper(0.29, 0) + 0.04], 0.05)
    finally:
        pl.arm.restore_gains()
        pl.close()


if __name__ == "__main__":
    main()
