import numpy as np
from plotter import Plotter
from drawing import to_robot
from cat import ellipse
from probe2 import WRIST_TL

def stats(rows, c_xy, r):
    L = np.array(rows); act = L[:, 6:8]; tgt = L[:, 0:2]
    d = np.linalg.norm(act - c_xy, axis=1) - r
    tr = np.linalg.norm(act - tgt, axis=1)
    return dict(radial_rms=np.sqrt((d**2).mean())*1000, radial_max=np.abs(d).max()*1000, track_rms=np.sqrt((tr**2).mean())*1000)

pl = Plotter(); pl.closed_loop = True; pl.I = None
try:
    pl.start(); pl.arm.set_torque_limit(4, WRIST_TL)
    u, v = -52, -38
    xy = to_robot(ellipse(u, v, 8, 8, n=48)); c = to_robot(np.array([[u, v]]))[0]
    pl.travel(*xy[0]); pl.log = []
    pl.stroke(xy)
    zd = pl.z_paper(*c) - pl.press
    down = [r for r in pl.log if abs(r[2] - zd) < 0.0015]
    np.save('track_closed2.npy', np.array(pl.log))
    print({k: round(float(x), 2) for k, x in stats(down, c, 0.008).items()})
    pl.log = None
    pl.line_to([0.29, 0.0, pl.z_paper(0.29, 0) + 0.04], 0.05)
finally:
    pl.close()
