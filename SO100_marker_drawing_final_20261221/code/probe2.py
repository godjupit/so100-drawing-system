"""Contact probe v2: record a full descent (fixed range), averaged tracking errors of
joints 2,3,4 at each step, then fit a hinge model  e(z) = b            for z > zc
                                                   e(z) = b + s*(zc-z) for z <= zc
on each joint and combine. Wrist torque-limited so overtravel force stays small."""
import sys
import time
import json
import numpy as np
from plotter import Plotter
from arm import SafetyStop

WRIST_TL = 100


def errs(pl, n=5):
    acc = np.zeros(3)
    for _ in range(n):
        p = pl.arm.read_pos([2, 3, 4])
        acc += [pl.arm.goal[i] - p[i] for i in (2, 3, 4)]
    return acc / n


def hinge_fit(z, e, zmin=None, zmax=None, drift=True):
    """grid search zc; returns zc, slope, sse"""
    z = np.asarray(z); e = np.asarray(e)
    best = None
    lo = zmin if zmin is not None else z.min() + 0.0015
    hi = zmax if zmax is not None else z.max() - 0.002
    for zc in np.arange(lo, hi, 0.00025):
        h = np.clip(zc - z, 0, None)
        A = np.c_[np.ones_like(z), z - z.mean(), h] if drift else np.c_[np.ones_like(z), h]
        sol, *_ = np.linalg.lstsq(A, e, rcond=None)
        sse = ((A @ sol - e) ** 2).sum()
        if best is None or sse < best[2]:
            best = (zc, sol[-1], sse, sol[0])
    return best


def descend(pl, x, y, z_hi, z_lo, step=0.0005, settle=2.0):
    pl.travel(x, y)
    pl.line_to([x, y, z_hi + 0.004], 0.03)
    pl.line_to([x, y, z_hi], 0.01)   # approach from above so gear backlash is on the same side
    time.sleep(settle)
    rec = []
    z = z_hi
    while z >= z_lo - 1e-9:
        pl.line_to([x, y, z], 0.01)
        time.sleep(0.08)
        rec.append([z, *errs(pl)])
        z -= step
    pl.line_to([x, y, z_hi + 0.008], 0.03)
    return np.array(rec)


def analyse(rec, verbose=True):
    z = rec[:, 0]
    out = {}
    # skip first 5 samples (backlash settling)
    zz, E = z[5:], rec[5:, 1:]
    for j, name in enumerate(("e2", "e3", "e4")):
        zc, s, sse, b = hinge_fit(zz, E[:, j])
        out[name] = (zc, s)
    # combined: normalise each joint by its fitted slope sign, sum
    sgn = np.array([np.sign(out[n][1]) or 1 for n in ("e2", "e3", "e4")])
    comb = (E * sgn).sum(axis=1)
    zc, s, sse, b = hinge_fit(zz, comb)
    out["comb"] = (zc, s)
    if verbose:
        for k, (zc, s) in out.items():
            print(f"  {k}: contact z={zc:+.4f}  slope={s*0.001:+.2f} ticks/mm")
    return out


if __name__ == "__main__":
    x, y, zh, zl = (float(v) for v in sys.argv[1:5])
    pl = Plotter()
    try:
        pl.start()
        pl.arm.set_torque_limit(4, WRIST_TL)
        rec = descend(pl, x, y, zh, zl)
        np.save(f"desc_{x:.3f}_{y:+.3f}.npy", rec)
        for r in rec:
            print(f"z={r[0]:+.4f}  e2={r[1]:+5.1f} e3={r[2]:+5.1f} e4={r[3]:+5.1f}")
        analyse(rec)
    except SafetyStop as e:
        print("SAFETY", e)
    finally:
        pl.close()


def coarse(pl, x, y, z_hi, z_floor, step=0.001, th=4.0):
    """descend with online detection on summed error; stops early. returns rough contact z"""
    pl.travel(x, y)
    pl.line_to([x, y, z_hi + 0.004], 0.03)
    pl.line_to([x, y, z_hi], 0.01)
    time.sleep(1.0)
    rec = []
    z = z_hi
    found = None
    while z >= z_floor:
        pl.line_to([x, y, z], 0.015)
        time.sleep(0.08)
        e = errs(pl, n=4).sum()
        rec.append((z, e))
        if len(rec) >= 12:
            base = np.median([r[1] for r in rec[5:-3]])
            if e - base > th and rec[-2][1] - base > th * 0.5:
                found = rec[-3][0]
                break
        z -= step
    pl.line_to([x, y, (found or z) + 0.010], 0.03)
    return found, rec


def coarse2(pl, x, y, z_hi, z_floor, step=0.001, th34=5.0, th2=8.0, thz=1.5, settle=2.0, log=print):
    """Coarse contact search robust to the slow shoulder (ID 2) settling transient seen
    with the axial pen mount: joints 3+4 are quiet -> compare against their running
    median; joint 2 is compared against a linear trend of its recent samples.
    Returns (rough contact z or None, rec rows [z, e2, e3, e4])."""
    pl.travel(x, y)
    pl.line_to([x, y, z_hi + 0.004], 0.03)
    pl.line_to([x, y, z_hi], 0.01)
    time.sleep(settle)
    rec = []
    z = z_hi
    found = None
    hits = 0
    while z >= z_floor - 1e-9:
        pl.line_to([x, y, z], 0.015)
        time.sleep(0.12)
        e = errs(pl, n=4)
        dz = (pl.actual_pen()[2] - z) * 1000.0   # mm, tip held above command => contact
        rec.append([z, *e, dz])
        if np.abs(e).max() > 45:
            log(f"  abort: joint error {e}")
            found = z
            break
        if len(rec) >= 10:
            R = np.array(rec)
            base34 = np.median(R[-10:-3, 2] + R[-10:-3, 3])
            d34 = (e[1] + e[2]) - base34
            w = R[-12:-3] if len(R) >= 12 else R[3:-3]
            A = np.c_[np.ones(len(w)), w[:, 0]]
            sol, *_ = np.linalg.lstsq(A, w[:, 1], rcond=None)
            d2 = e[0] - (sol[0] + sol[1] * z)
            sol4, *_ = np.linalg.lstsq(A, w[:, 4], rcond=None)
            ddz = dz - (sol4[0] + sol4[1] * z)
            hit = d34 > th34 or d2 > th2 or ddz > thz
            hits = hits + 1 if hit else 0
            if hits >= 2:
                found = rec[-3][0]
                log(f"  contact trigger at z={z:+.4f}: d34={d34:+.1f} d2={d2:+.1f} ddz={ddz:+.2f}mm")
                break
        z -= step
    pl.line_to([x, y, (found if found is not None else z) + 0.010], 0.03)
    return found, np.array(rec)
