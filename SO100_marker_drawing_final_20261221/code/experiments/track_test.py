"""Compare open-loop vs closed-loop XY tracking on small circles (logged via encoders+FK)."""
import numpy as np
from plotter import Plotter
from drawing import to_robot
from cat import ellipse
from probe2 import WRIST_TL
from arm import SafetyStop


def stats(log, c_xy, r):
    L = np.array(log)
    act = L[:, 6:8]
    tgt = L[:, 0:2]
    # only samples on the circle (pen down): z below plane-ish, take all here
    d_act = np.linalg.norm(act - c_xy, axis=1) - r
    track = np.linalg.norm(act - tgt, axis=1)
    return dict(radial_err_rms_mm=float(np.sqrt((d_act ** 2).mean()) * 1000),
                radial_err_max_mm=float(np.abs(d_act).max() * 1000),
                track_err_rms_mm=float(np.sqrt((track ** 2).mean()) * 1000),
                track_err_max_mm=float(track.max() * 1000))


pl = Plotter()
try:
    pl.start()
    pl.arm.set_torque_limit(4, WRIST_TL)
    for name, (u, v), closed in [("open", (-52, 25), False), ("closed", (-52, -8), True)]:
        circ = ellipse(u, v, 8, 8, n=48)
        xy = to_robot(circ)
        c_xy = to_robot(np.array([[u, v]]))[0]
        pl.closed_loop = closed
        pl.I = None
        pl.travel(*xy[0])
        pl.log = []
        pl.stroke(xy)
        # keep only the drawing part (pen-down path): rows whose target z is the down height
        L = np.array(pl.log)
        zdown = pl.z_paper(*c_xy) - pl.press
        down = [r for r in pl.log if abs(r[2] - zdown) < 0.0015]
        s = stats(down, c_xy, 0.008)
        np.save(f"track_{name}.npy", L)
        print(name, {k: round(v, 2) for k, v in s.items()})
    pl.closed_loop = False
    pl.log = None
    pl.line_to([0.29, 0.0, pl.z_paper(0.29, 0) + 0.04], 0.05)
except SafetyStop as e:
    print("SAFETY", e)
finally:
    pl.close()
