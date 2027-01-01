"""High-level drawing: paths in millimetres in an image frame
(u = right, v = up when looking at the paper from behind the robot),
centred on the paper centre. Maps to robot metres:
    x = cx + v/1000   (up = away from the robot)
    y = cy - u/1000   (right = robot's right)
"""
import sys
import time
import numpy as np
from plotter import Plotter
from probe2 import WRIST_TL
from arm import SafetyStop

from ik import load_cal as _load_cal
_cal = _load_cal()
CENTER = tuple(_cal.get("center", (0.29, 0.0)))
# safe drawing box (robot metres): centre +- box_half
_bh = _cal.get("box_half", (0.065, 0.065))
XMIN, XMAX, YMIN, YMAX = CENTER[0] - _bh[0], CENTER[0] + _bh[0], CENTER[1] - _bh[1], CENTER[1] + _bh[1]


def to_robot(path_mm, center=CENTER):
    p = np.asarray(path_mm, float)
    return np.c_[center[0] + p[:, 1] / 1000.0, center[1] - p[:, 0] / 1000.0]


def check_bounds(paths_xy):
    for p in paths_xy:
        if p[:, 0].min() < XMIN - 1e-6 or p[:, 0].max() > XMAX + 1e-6 or \
           p[:, 1].min() < YMIN - 1e-6 or p[:, 1].max() > YMAX + 1e-6:
            raise ValueError("path outside safe drawing box")


def pull_only(paths, thresh=0.35, min_run=0.003):
    """The pen leans with its tip toward the robot, so moving toward the robot (-x)
    pushes the tip and it chatters (dashed lines). Split every polyline into runs and
    reverse the runs that move toward the robot, so every stroke is drawn pulling."""
    out = []
    for p in paths:
        p = np.asarray(p, float)
        seg = np.diff(p, axis=0)
        ln = np.linalg.norm(seg, axis=1)
        keep = ln > 1e-9
        p = np.vstack([p[:1], p[1:][keep]])
        seg, ln = seg[keep], ln[keep]
        if len(seg) == 0:
            continue
        cls = (seg[:, 0] / ln < -thresh).astype(int)   # 1 = push segment
        closed = np.linalg.norm(p[0] - p[-1]) < 1e-6
        if closed and cls.min() != cls.max():
            # rotate the loop so it starts on a class boundary
            b = int(np.argmax(cls != cls[-1]))
            p = np.vstack([p[b:-1], p[:b + 1]])
            seg = np.diff(p, axis=0); ln = np.linalg.norm(seg, axis=1)
            cls = (seg[:, 0] / ln < -thresh).astype(int)
        # runs, then absorb short runs into the previous run
        runs = []
        for i, c in enumerate(cls):
            if runs and runs[-1][0] == c:
                runs[-1][2] = i + 1; runs[-1][3] += ln[i]
            else:
                runs.append([c, i, i + 1, ln[i]])
        merged = []
        for r in runs:
            if merged and (r[3] < min_run or merged[-1][3] < min_run):
                m = merged[-1]
                big = m if m[3] >= r[3] else r
                merged[-1] = [big[0], m[1], r[2], m[3] + r[3]]
            elif merged and merged[-1][0] == r[0]:
                merged[-1][2] = r[2]; merged[-1][3] += r[3]
            else:
                merged.append(list(r))
        for c, a, b, _ in merged:
            piece = p[a:b + 1]
            out.append(piece[::-1] if c == 1 else piece)
    return out


def segment_paths(paths, seg_len=0.008, overlap=0.0015):
    """Cut each polyline into short pieces (arc length seg_len), each piece starting
    `overlap` before the previous one ended so the ink joins. Every piece gets its own
    lift + fresh press -> firm contact at every start, no long dashed runs."""
    out = []
    for p in paths:
        p = np.asarray(p, float)
        d = np.r_[0, np.cumsum(np.linalg.norm(np.diff(p, axis=0), axis=1))]
        L = d[-1]
        if L <= seg_len * 1.3:
            out.append(p)
            continue
        n = int(np.ceil(L / seg_len))
        step = L / n
        for i in range(n):
            a = max(0.0, i * step - (overlap if i else 0.0))
            b = min(L, (i + 1) * step)
            ts = np.r_[a, d[(d > a) & (d < b)], b]
            piece = np.c_[np.interp(ts, d, p[:, 0]), np.interp(ts, d, p[:, 1])]
            out.append(piece)
    return out


def order_paths(paths, allow_reverse=True):
    """greedy nearest-neighbour ordering (optionally with reversal) to cut pen-up travel"""
    paths = [np.asarray(p) for p in paths if len(p) >= 2]
    out = []
    cur = np.array([CENTER[0], CENTER[1]])
    while paths:
        best, bi, rev = None, 0, False
        for i, p in enumerate(paths):
            d0 = np.linalg.norm(p[0] - cur); d1 = np.linalg.norm(p[-1] - cur)
            if best is None or d0 < best: best, bi, rev = d0, i, False
            if allow_reverse and d1 < best: best, bi, rev = d1, i, True
        p = paths.pop(bi)
        if rev: p = p[::-1]
        out.append(p)
        cur = p[-1]
    return out


PAN_GAINS = dict(P=32, I=0)   # factory. I=3 caused tangential oscillation with the outer loop (cat #5, star A/B test)


def close_overlap(p, ov=0.002):
    """closed polyline: continue ov metres past the start so the ink joins"""
    p = np.asarray(p, float)
    if len(p) < 3 or np.linalg.norm(p[0] - p[-1]) > 1e-4:
        return p
    d = np.r_[0, np.cumsum(np.linalg.norm(np.diff(p, axis=0), axis=1))]
    ts = np.r_[d[(d > 0) & (d < ov)], ov]
    ext = np.c_[np.interp(ts, d, p[:, 0]), np.interp(ts, d, p[:, 1])]
    return np.vstack([p, ext])


def _clean(p):
    p = np.asarray(p, float)
    keep = np.r_[True, np.linalg.norm(np.diff(p, axis=0), axis=1) > 1e-9]
    return p[keep]


def _extend_end(p, ext):
    d = p[-1] - p[-2]
    n = np.linalg.norm(d)
    return p if n < 1e-9 else np.vstack([p, p[-1] + d / n * ext])


def split_corners(p, angle_deg=60.0, ext=0.0, loop_ov=0.005):
    """Pen flex makes the tip lag a few mm, so a sharp turn drawn in one go gets rounded.
    Cut the polyline at every turn sharper than angle_deg: each side is its own stroke and
    starts exactly on the corner. ext extends every piece end (the lagging end) by ext metres.
    A closed loop with corners is first rotated to start on a corner (no closing overlap
    needed); a smooth closed loop instead runs loop_ov past its start to hide the start kink."""
    p = _clean(p)
    if len(p) < 3:
        return [p]
    closed = np.linalg.norm(p[0] - p[-1]) < 1e-4
    cos_t = np.cos(np.radians(angle_deg))
    if closed:
        v = p[:-1]
        n = len(v)
        if n < 3:
            return [p]
        u_in = v - np.roll(v, 1, axis=0)
        u_out = np.roll(v, -1, axis=0) - v
        u_in /= np.linalg.norm(u_in, axis=1)[:, None]
        u_out /= np.linalg.norm(u_out, axis=1)[:, None]
        corners = np.where((u_in * u_out).sum(1) < cos_t)[0]
        if len(corners) == 0:
            return [close_overlap(p, loop_ov) if loop_ov else p]
        c = int(corners[0])
        p = np.vstack([v[c:], v[:c], v[c:c + 1]])
    seg = np.diff(p, axis=0)
    u = seg / np.linalg.norm(seg, axis=1)[:, None]
    cut = [i + 1 for i in range(len(u) - 1) if u[i] @ u[i + 1] < cos_t]
    idx = [0] + cut + [len(p) - 1]
    out = []
    for a, b in zip(idx[:-1], idx[1:]):
        piece = p[a:b + 1]
        out.append(_extend_end(piece, ext) if ext else piece)
    return out


def plan(paths_mm, center=CENTER, pull=False, seg_len=None, overlap=0.002, seg_overlap=0.0015,
         corner_deg=None, corner_ext=0.0, loop_ov=0.005):
    xy = [to_robot(p, center) for p in paths_mm]
    check_bounds(xy)
    if corner_deg:
        xy = [q for p in xy for q in split_corners(p, corner_deg, corner_ext, loop_ov)]
    elif overlap:
        xy = [close_overlap(p, overlap) for p in xy]
    if pull:
        xy = pull_only(xy)
    xy = order_paths(xy, allow_reverse=not pull)
    if seg_len:
        xy = segment_paths(xy, seg_len, seg_overlap)   # keeps the path order, splits in place
    return xy


def draw_paths_mm(paths_mm, press=None, speed=None, center=CENTER, log_file=None,
                  pull=False, seg_len=None, lift=None, seg_overlap=0.0015,
                  corner_deg=None, corner_ext=0.0, loop_ov=0.005):
    xy = plan(paths_mm, center, pull, seg_len, seg_overlap=seg_overlap,
              corner_deg=corner_deg, corner_ext=corner_ext, loop_ov=loop_ov)
    pl = Plotter()
    pl.closed_loop = True   # encoder+FK outer loop removes friction/backlash dead zone
    pl.I = None
    if press is not None: pl.press = press
    if speed is not None: pl.draw_speed = speed
    if lift is not None: pl.lift = lift
    total = sum(np.linalg.norm(np.diff(p, axis=0), axis=1).sum() for p in xy)
    print(f"{len(xy)} strokes, {total*1000:.0f} mm of ink")
    t0 = time.time()
    rows = []
    try:
        pl.start()
        pl.arm.set_torque_limit(4, WRIST_TL)
        pl.arm.set_gains(1, **PAN_GAINS)
        for k, p in enumerate(xy):
            if log_file:
                pl.log = []
            pl.stroke(p)
            if log_file:
                rows += [[k, *r] for r in pl.log]
            if k % 10 == 0:
                print(f"  stroke {k+1}/{len(xy)}  t={time.time()-t0:.0f}s  temps={pl.arm.read_temp([2,3,4,6])}")
        pl.line_to([CENTER[0] - 0.02, CENTER[1], pl.z_paper(*CENTER) + pl.lift], 0.03)
    except SafetyStop as e:
        print("SAFETY STOP", e)
    finally:
        try:
            pl.arm.restore_gains()
        except Exception as e:
            print("restore gains failed:", e)
        pl.close()
        if log_file:
            np.save(log_file, np.array(rows))
            import json
            json.dump([p.tolist() for p in xy], open(log_file.replace(".npy", "_paths.json"), "w"))
    print(f"done in {time.time()-t0:.0f}s")


def circle(r, cx=0, cy=0, n=72):
    a = np.linspace(0, 2 * np.pi, n + 1)
    return np.c_[cx + r * np.cos(a), cy + r * np.sin(a)]


if __name__ == "__main__":
    sq = [(-30, -30), (30, -30), (30, 30), (-30, 30), (-30, -30)]
    draw_paths_mm([sq, circle(22)], press=0.0025, speed=0.025)
