"""Contact detection via friction: at (x,y) descend step by step; at each height do a
small tangential wiggle and record the pan servo (id 1) load during motion. Drag on
paper -> |load| rises. Stops as soon as contact is seen, so the pen barely presses."""
import sys
import time
import json
import numpy as np
from plotter import Plotter
from arm import SafetyStop


def wiggle_load(pl, x, y, z, amp=0.006, speed=0.02):
    """move +amp, -amp, back to center in y at height z; return mean |load| of id1 while moving"""
    loads = []
    for yy in (y + amp, y - amp, y):
        p = np.array([x, yy, z])
        d = np.linalg.norm(p - pl.pos)
        n = max(2, int(np.ceil(d / speed * pl.hz)))
        pts = [pl.pos + (p - pl.pos) * s for s in np.linspace(0, 1, n + 1)[1:]]
        seq = pl._goto_seq(pts)
        t0 = time.perf_counter()
        for k, g in enumerate(seq, 1):
            pl.arm.send(g)
            if k % 2 == 0 and 0.2 < k / len(seq) < 0.9:
                loads.append(pl.arm.read_load([1])[1])
            dt = t0 + k / pl.hz - time.perf_counter()
            if dt > 0:
                time.sleep(dt)
        pl.pos = p
    loads = np.array(loads)
    return np.abs(loads).mean(), loads


def friction_probe(pl, x, y, z_start, z_floor, step=0.001, thresh=None, verbose=True):
    pl.travel(x, y)
    pl.line_to([x, y, z_start], 0.03)
    hist = []
    z = z_start
    contact = None
    while z >= z_floor:
        m, raw = wiggle_load(pl, x, y, z)
        hist.append((z, m))
        if verbose:
            print(f"z={z:+.4f} |load1|={m:6.1f}  raw={raw.astype(int).tolist()}")
        if len(hist) >= 4:
            base = np.median([h[1] for h in hist[:-1]])
            th = thresh if thresh else max(25, 2.5 * base)
            if m > base + th and hist[-2][1] > base + 0.5 * th:
                contact = hist[-2][0] + step * 0.5
                break
        z -= step
    pl.line_to([x, y, (contact or z) + 0.012], 0.03)
    return contact, hist


if __name__ == "__main__":
    x = float(sys.argv[1]); y = float(sys.argv[2])
    z0 = float(sys.argv[3]); zf = float(sys.argv[4])
    pl = Plotter()
    try:
        pl.start()
        c, h = friction_probe(pl, x, y, z0, zf)
        print("CONTACT", c)
    except SafetyStop as e:
        print("SAFETY", e)
    finally:
        pl.close()
