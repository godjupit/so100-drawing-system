"""Height-ladder calibration: at each site draw N short radial strokes, each DZ
lower than the previous (first stroke = highest, on the robot's right side of the
group). Count of visible strokes -> contact height between rung (N-count-1) and (N-count).
Usage: python ladder.py            -> draw
       python ladder.py fit c1 c2 c3 c4   -> fit plane from counts, save to pen_cal.json
"""
import sys
import json
import numpy as np
from plotter import run_safely
from ik import load_cal, save_cal

SITES = {"near_right": (0.24, -0.045), "near_left": (0.24, 0.045),
         "far_right": (0.34, -0.045), "far_left": (0.34, 0.045)}
Z0, DZ, N = -0.0770, 0.0025, 7
LEN, GAP = 0.010, 0.006


def rung_y(cy, k):
    return cy + (k - (N - 1) / 2) * GAP


def ladders(pl):
    pl.plane = {"a": Z0, "b": 0, "c": 0}; pl.surface = None  # pen-up height relative to top rung
    for name, (cx, cy) in SITES.items():
        print("site", name)
        for k in range(N):
            z = Z0 - DZ * k
            pl.stroke([(cx - LEN / 2, rung_y(cy, k)), (cx + LEN / 2, rung_y(cy, k))], z_override=z)
    pl.line_to([0.29, 0.0, Z0 + 0.03], 0.05)


def fit(counts):
    pts = []
    for (name, (cx, cy)), c in zip(SITES.items(), counts):
        # visible = last c rungs. highest visible rung k = N - c ; lowest invisible k = N - c - 1
        if c <= 0 or c >= N:
            print(f"{name}: count {c} out of range, skipping")
            continue
        z_vis = Z0 - DZ * (N - c)
        z_inv = Z0 - DZ * (N - c - 1)
        pts.append((cx, cy, 0.5 * (z_vis + z_inv)))
    pts = np.array(pts)
    A = np.c_[np.ones(len(pts)), pts[:, 0], pts[:, 1]]
    sol, *_ = np.linalg.lstsq(A, pts[:, 2], rcond=None)
    res = A @ sol - pts[:, 2]
    print("contact points:", pts.round(4))
    print("plane a,b,c:", sol, "residuals mm:", (res * 1000).round(2))
    cal = load_cal()
    cal["plane"] = {"a": float(sol[0]), "b": float(sol[1]), "c": float(sol[2])}
    save_cal(cal)


if __name__ == "__main__":
    if len(sys.argv) > 1 and sys.argv[1] == "fit":
        fit([int(v) for v in sys.argv[2:]])
    else:
        run_safely(ladders)
