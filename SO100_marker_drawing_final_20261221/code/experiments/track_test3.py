"""Compare stick-slip mitigation on r=8mm circles in the left margin (encoder-logged)."""
import numpy as np
from plotter import Plotter
from drawing import to_robot
from cat import ellipse
from probe2 import WRIST_TL

CONFIGS = [  # name, (u,v) centre, speed m/s, servo_speed
    ("base 25mm/s", (-52, 40), 0.025, False),
    ("fast 45mm/s", (-52, 15), 0.045, False),
    ("spd-prof 25mm/s", (-52, -10), 0.025, True),
    ("spd-prof 45mm/s", (-52, -35), 0.045, True),
]


def metrics(rows, c_xy, r):
    L = np.array(rows)
    act, tgt = L[:, 6:8], L[:, 0:2]
    d = np.linalg.norm(act - c_xy, axis=1) - r
    # jaggedness: deviation of actual path from its own 7-sample moving average
    k = 7
    sm = np.array([np.convolve(act[:, j], np.ones(k) / k, mode="same") for j in range(2)]).T
    jag = np.linalg.norm(act - sm, axis=1)[k:-k]
    return (np.sqrt((d ** 2).mean()) * 1000, np.abs(d).max() * 1000, np.sqrt((jag ** 2).mean()) * 1000)


if __name__ == "__main__":
    pl = Plotter()
    pl.closed_loop = True
    try:
        pl.start()
        pl.arm.set_torque_limit(4, WRIST_TL)
        for name, (u, v), spd, ss in CONFIGS:
            pl.I = None
            pl.draw_speed = spd
            pl.servo_speed = ss
            xy = to_robot(ellipse(u, v, 8, 8, n=64))
            c = to_robot(np.array([[u, v]]))[0]
            pl.log = []
            pl.stroke(xy)
            zd = pl.z_paper(*c) - pl.press
            down = [r for r in pl.log if abs(r[2] - zd) < 0.0012]
            rr, rm, jg = metrics(down, c, 0.008)
            print(f"{name:18s} radial rms {rr:4.2f} mm  max {rm:4.2f}  jaggedness {jg:4.2f} mm", flush=True)
            np.save(f"t3_{name.split()[0]}_{int(spd*1000)}.npy", np.array(pl.log))
            pl.servo_speed = False
            pl.arm.reset_speed()
        pl.log = None
        pl.line_to([0.29, 0.0, pl.z_paper(0.29, 0) + 0.04], 0.05)
    finally:
        pl.arm.reset_speed()
        pl.close()
