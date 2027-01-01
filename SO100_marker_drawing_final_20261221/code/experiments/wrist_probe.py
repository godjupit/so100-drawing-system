"""Contact probe using a torque-limited (compliant) wrist as a force sensor.
Pen pushing up on the paper rotates the gripper up against gravity -> wrist pitch
(id 4) tracking error changes. Torque limit keeps the pen force small (~1-2 N)."""
import sys
import time
import numpy as np
from plotter import Plotter
from arm import SafetyStop

WRIST_TL = 100  # 10 % torque limit on wrist pitch while drawing/probing


def wrist_err(pl, n=3):
    e = []
    for _ in range(n):
        e.append(pl.arm.goal[4] - pl.arm.read_pos([4])[4])
    return float(np.mean(e))


def wrist_probe(pl, x, y, z_start, z_floor, step=0.0005, dwell=0.12, dth=3.0, verbose=True):
    pl.travel(x, y)
    pl.line_to([x, y, z_start], 0.03)
    time.sleep(1.5)
    hist = []
    z = z_start
    contact = None
    while z >= z_floor:
        pl.line_to([x, y, z], 0.01)
        time.sleep(dwell)
        e = wrist_err(pl)
        hist.append((z, e))
        if verbose:
            print(f"z={z:+.4f} err4={e:+.1f}")
        if len(hist) >= 12:
            base = np.median([h[1] for h in hist[5:11]])
            if e - base >= dth and hist[-2][1] - base >= dth * 0.5:
                # contact began where the upward deviation first exceeded 1.5 ticks
                for zz, ee in hist[11:]:
                    if ee - base >= 1.5:
                        contact = zz + step
                        break
                break
        z -= step
    pl.line_to([x, y, (contact if contact else z) + 0.012], 0.03)
    return contact, hist


if __name__ == "__main__":
    x, y, z0, zf = (float(v) for v in sys.argv[1:5])
    pl = Plotter()
    try:
        pl.start()
        pl.arm.set_torque_limit(4, WRIST_TL)
        c, h = wrist_probe(pl, x, y, z0, zf)
        print("CONTACT", c)
    except SafetyStop as e:
        print("SAFETY", e)
    finally:
        pl.close()
