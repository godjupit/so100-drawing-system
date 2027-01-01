"""Sitting cat line drawing as vector strokes (mm, u right / v up, ~100 x 110 mm)."""
import sys
import numpy as np


def catmull(pts, n=10, closed=False):
    """Catmull-Rom spline through points"""
    P = np.asarray(pts, float)
    if closed:
        P = np.vstack([P[-1], P, P[0], P[1]])
    else:
        P = np.vstack([2 * P[0] - P[1], P, 2 * P[-1] - P[-2]])
    out = []
    for i in range(1, len(P) - 2):
        p0, p1, p2, p3 = P[i - 1], P[i], P[i + 1], P[i + 2]
        for t in np.linspace(0, 1, n, endpoint=False):
            t2, t3 = t * t, t * t * t
            out.append(0.5 * ((2 * p1) + (-p0 + p2) * t + (2 * p0 - 5 * p1 + 4 * p2 - p3) * t2
                              + (-p0 + 3 * p1 - 3 * p2 + p3) * t3))
    out.append(P[-2])
    return np.array(out)


def ellipse(cx, cy, rx, ry, n=40):
    a = np.linspace(0, 2 * np.pi, n + 1)
    return np.c_[cx + rx * np.cos(a), cy + ry * np.sin(a)]


def mirror(p):
    p = np.asarray(p, float).copy()
    p[:, 0] *= -1
    return p


def cat_paths():
    paths = []
    # --- head outline: ears are sharp corners, rest smooth
    left_ear = np.array([(-27, 36), (-24, 55), (-10, 43)], float)
    top = catmull([(-10, 43), (0, 45), (10, 43)], n=8)
    right_ear = np.array([(10, 43), (24, 55), (27, 36)], float)
    jaw = catmull([(27, 36), (30, 24), (28, 12), (20, 3), (0, -1), (-20, 3), (-28, 12), (-30, 24), (-27, 36)], n=8)
    head = np.vstack([left_ear, top[1:], right_ear[1:], jaw[1:]])
    paths.append(head)
    # inner ears
    paths.append(np.array([(-21, 41), (-22.5, 50), (-14, 43)]))
    paths.append(mirror([(-21, 41), (-22.5, 50), (-14, 43)]))
    # eyes + slit pupils
    for sx in (-1, 1):
        paths.append(ellipse(12 * sx, 23, 6, 7.5))
        paths.append(np.array([(12 * sx, 18.5), (12 * sx, 27.5)]))
    # nose + mouth (omega)
    paths.append(np.array([(-4.5, 15), (4.5, 15), (0, 10), (-4.5, 15)]))
    mouth_l = catmull([(0, 10), (0, 7), (-3.5, 4.3), (-7, 4.8), (-9, 8)], n=6)
    paths.append(np.vstack([mouth_l[::-1], mirror(mouth_l)[1:]]))
    # whiskers
    for w in [((-15, 13), (-36, 17)), ((-15, 10), (-37, 9)), ((-15, 7), (-34, 1))]:
        paths.append(np.array(w, float))
        paths.append(mirror(w))
    # body (open path from left neck to right neck, around the bottom)
    body = catmull([(-20, 2.5), (-27, -14), (-31, -32), (-29, -45), (-22, -52),
                    (0, -53), (22, -52), (29, -45), (31, -32), (27, -14), (20, 2.5)], n=8)
    paths.append(body)
    # front paws: two bumps on the bottom + leg lines
    for sx in (-1, 1):
        paw = catmull([(16 * sx, -52.5), (15.5 * sx, -47), (10 * sx, -44.5), (4.5 * sx, -47), (4 * sx, -52.8)], n=6)
        paths.append(paw)
        paths.append(np.array([(4.5 * sx, -47), (5 * sx, -30)]))
    # chest fur
    paths.append(np.array([(-6, -10), (-3, -14), (0, -10), (3, -14), (6, -10)]))
    # tail: band curling up on the right
    outer = catmull([(29, -47), (40, -51), (48, -43), (50, -30), (47, -18), (42, -13)], n=8)
    tip = catmull([(42, -13), (39.5, -13.5), (39, -16)], n=5)
    inner = catmull([(39, -16), (43, -22), (45, -31), (43, -40), (37, -44.5), (30.5, -43)], n=8)
    paths.append(np.vstack([outer, tip[1:], inner[1:]]))
    return paths


def preview(paths, fn):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(figsize=(5, 5.5))
    for p in paths:
        ax.plot(p[:, 0], p[:, 1], "k-", lw=1.6)
    ax.set_aspect("equal")
    ax.set_xlim(-65, 65); ax.set_ylim(-65, 65)
    ax.set_title("cat (mm), up = away from robot")
    fig.savefig(fn, dpi=110, bbox_inches="tight")


if __name__ == "__main__":
    P = cat_paths()
    if len(sys.argv) > 1 and sys.argv[1] == "draw":
        from drawing import draw_paths_mm
        draw_paths_mm(P, log_file='cat_log.npy', seg_len=0.008, lift=0.020)
    else:
        preview(P, "cat_preview.png")
        print(len(P), "paths, ink length mm:", round(sum(np.linalg.norm(np.diff(p, axis=0), axis=1).sum() for p in P)))
