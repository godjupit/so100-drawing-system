"""End-to-end: text prompt -> picture -> strokes -> (preview) -> robot drawing.

  python draw_prompt.py "一只猫"                 # preview only (runs/<time>_<kw>/preview.png)
  python draw_prompt.py "一只猫" --pick 1        # use the 2nd search candidate
  python draw_prompt.py "一只猫" --run           # preview, then draw on the arm, then rest
  python draw_prompt.py --image pic.png --run    # raster route (any picture)
  python draw_prompt.py --svg file.svg --run     # vector route (any SVG)
Only --run moves the arm."""
import argparse
import json
import os
import time
import numpy as np

import text2pic
import pic2strokes as ps

HERE = os.path.dirname(os.path.abspath(__file__))


def reach_ok(paths_mm, margin_x=0.006):
    """every point reachable at pen-down and travel height, with room for the XY loop"""
    from ik import load_cal, PenIK
    from drawing import to_robot, XMIN, XMAX, YMIN, YMAX
    cal = load_cal()
    ik = PenIK(cal)
    zd = cal["plane"]["a"] - cal["press"]
    zu = cal["plane"]["a"] + cal["lift"]
    for p in paths_mm:
        xy = to_robot(p)
        if xy[:, 0].min() < XMIN or xy[:, 0].max() > XMAX or xy[:, 1].min() < YMIN or xy[:, 1].max() > YMAX:
            return False
        for x, y in xy[:: max(1, len(xy) // 12)].tolist() + [xy[-1].tolist()]:
            for dx in (0.0, margin_x):
                for z in (zd, zu):
                    _, e = ik.ticks([x + dx, y, z])
                    if e > 0.5:
                        return False
    return True


def layout(groups, w, h):
    """groups: list (1 or 2) of polyline lists -> one list of mm polylines"""
    if len(groups) == 1:
        return ps.fit(groups[0], w, h)
    out = []
    gw = w / 2 - 3
    for i, g in enumerate(groups):
        out += ps.fit(g, gw, h, center=((-1 if i == 0 else 1) * (gw / 2 + 3), 0.0))
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("prompt", nargs="?", default=None)
    ap.add_argument("--pick", type=int, default=0, help="candidate index per keyword")
    ap.add_argument("--icon", default=None, help="force an icon id, e.g. tabler:cat")
    ap.add_argument("--image", default=None)
    ap.add_argument("--svg", default=None)
    ap.add_argument("--w", type=float, default=80.0, help="max width (mm, left-right)")
    ap.add_argument("--h", type=float, default=60.0, help="max height (mm, away from robot)")
    ap.add_argument("--run", action="store_true")
    a = ap.parse_args()

    tag = time.strftime("%m%d_%H%M%S")
    groups, label = [], ""
    if a.image:
        groups = [ps.image_to_polylines(a.image)]
        label = os.path.splitext(os.path.basename(a.image))[0]
    elif a.svg:
        groups = [ps.svg_to_polylines(open(a.svg, encoding="utf-8").read())]
        label = os.path.splitext(os.path.basename(a.svg))[0]
    else:
        ids = []
        if a.icon:
            ids = [a.icon]
        else:
            kws = text2pic.keywords(a.prompt or "")
            print("keywords:", kws)
            if not kws:
                raise SystemExit("no keyword recognised: add it to text2pic.ZH2EN or pass an English word / --icon")
            for kw in kws:
                c = text2pic.candidates(kw)
                print(f"  {kw}: candidates {c[:6]}")
                if not c:
                    raise SystemExit(f"no icon found for '{kw}'")
                ids.append(c[min(a.pick, len(c) - 1)])
        for i in ids:
            groups.append(ps.svg_to_polylines(text2pic.fetch_svg(i)))
        label = "+".join(i.split(":")[1] for i in ids)
        print("using", ids)

    w, h = a.w, a.h
    for _ in range(8):
        paths = ps.cleanup(layout(groups, w, h))
        if a.image:   # skeleton spurs at sharp corners: drop very short strokes
            paths = [p for p in paths if ps.length(p) >= 3.0] or paths
        if reach_ok(paths):
            break
        w, h = w * 0.9, h * 0.9
    else:
        raise SystemExit("could not fit the drawing into the reachable area")
    run_dir = os.path.join(HERE, "runs", f"{tag}_{label}")
    os.makedirs(run_dir, exist_ok=True)
    from drawing import CENTER, XMIN, XMAX, YMIN, YMAX
    box_uv = (-(YMAX - CENTER[1]) * 1000, -(YMIN - CENTER[1]) * 1000, (XMIN - CENTER[0]) * 1000, (XMAX - CENTER[0]) * 1000)
    L = sum(ps.length(p) for p in paths)
    pv = ps.render_preview(paths, os.path.join(run_dir, "preview.png"), box=box_uv,
                           title=f"{a.prompt or label}: {len(paths)} strokes, {L:.0f} mm, {w:.0f}x{h:.0f} mm max")
    json.dump([p.tolist() for p in paths], open(os.path.join(run_dir, "paths_mm.json"), "w"))
    print(f"{len(paths)} strokes, {L:.0f} mm of ink, size limit {w:.0f} x {h:.0f} mm")
    print("preview:", pv)
    if a.run:
        from drawing import draw_paths_mm
        from plotter import Plotter
        from rest import go_rest
        draw_paths_mm(paths, log_file=os.path.join(run_dir, "log.npy"))
        pl = Plotter()
        try:
            pl.start()
            go_rest(pl)
        finally:
            pl.close()


if __name__ == "__main__":
    main()
