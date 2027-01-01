"""Step 2 of the pipeline: picture -> pen strokes (polylines in mm, u right / v up).

* svg_to_polylines(svg_text)   : vector route (icons, any SVG); strokes and fill outlines
* image_to_polylines(path)     : raster route (any PNG/JPG, e.g. a text-to-image result):
                                 threshold -> skeleton (line art) or contours (filled art)
* fit(polys, w_mm, h_mm)       : centre + scale into the drawable area
* cleanup(polys_mm)            : simplify, join touching strokes, tiny strokes -> dots
* render_preview(...)          : PNG drawn with the real marker width (~4.5 mm)
"""
import io
import numpy as np

LINE_MM = 4.5


# ----------------------------------------------------------------------------- vector
def svg_to_polylines(svg_text, step=None):
    import re
    from svgelements import SVG, Shape, Path, Move, Close, Line
    # icon SVGs use width="1em": svgelements cannot resolve em -> use the viewBox size
    vb = re.search(r'viewBox="\s*([-\d.]+)[\s,]+([-\d.]+)[\s,]+([-\d.]+)[\s,]+([-\d.]+)', svg_text)
    if vb:
        svg_text = re.sub(r'\s(width|height)="[^"]*"', "", svg_text, count=2)
        svg_text = svg_text.replace("<svg", f'<svg width="{vb.group(3)}" height="{vb.group(4)}"', 1)
    svg = SVG.parse(io.StringIO(svg_text), reify=True)
    polys = []
    for e in svg.elements():
        if not isinstance(e, Shape):
            continue
        stroke = getattr(e, "stroke", None)
        fill = getattr(e, "fill", None)
        no_stroke = stroke is None or getattr(stroke, "value", None) is None
        no_fill = fill is None or getattr(fill, "value", None) is None
        if no_stroke and no_fill:
            continue
        p = abs(Path(e))
        bb = p.bbox()
        if bb is None:
            continue
        size = max(bb[2] - bb[0], bb[3] - bb[1], 1e-9)
        st = step or max(size, 1.0) / 200.0
        cur = []
        start = None
        for seg in p:
            if isinstance(seg, Move):
                if len(cur) > 1:
                    polys.append(np.array(cur))
                cur = [(seg.end.x, seg.end.y)]
                start = (seg.end.x, seg.end.y)
            elif isinstance(seg, Close):
                if start is not None and cur:
                    cur.append(start)
                if len(cur) > 1:
                    polys.append(np.array(cur))
                cur = [start] if start is not None else []
            elif isinstance(seg, Line):
                if not cur:
                    cur = [(seg.start.x, seg.start.y)]
                cur.append((seg.end.x, seg.end.y))
            else:
                if not cur:
                    cur = [(seg.start.x, seg.start.y)]
                try:
                    L = seg.length(error=1e-3)
                except Exception:
                    L = st * 10
                n = max(2, int(np.ceil(L / st)))
                for t in np.linspace(0, 1, n + 1)[1:]:
                    q = seg.point(t)
                    cur.append((q.x, q.y))
        if len(cur) > 1:
            polys.append(np.array(cur))
    # svg y points down -> flip so v is up
    return [np.c_[p[:, 0], -p[:, 1]] for p in polys]


# ----------------------------------------------------------------------------- raster
def image_to_polylines(path, max_px=400, mode="auto"):
    import cv2
    from skimage.morphology import skeletonize
    img = cv2.imread(path, cv2.IMREAD_UNCHANGED)
    if img is None:
        raise FileNotFoundError(path)
    if img.ndim == 3 and img.shape[2] == 4:                  # transparent PNG: alpha = ink
        a = img[:, :, 3]
        gray = np.where(a > 0, cv2.cvtColor(img[:, :, :3], cv2.COLOR_BGR2GRAY), 255).astype(np.uint8)
    elif img.ndim == 3:
        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    else:
        gray = img
    s = max_px / max(gray.shape)
    if s < 1:
        gray = cv2.resize(gray, None, fx=s, fy=s, interpolation=cv2.INTER_AREA)
    gray = cv2.GaussianBlur(gray, (3, 3), 0)
    _, bw = cv2.threshold(gray, 0, 255, cv2.THRESH_BINARY_INV + cv2.THRESH_OTSU)
    border = np.r_[bw[0], bw[-1], bw[:, 0], bw[:, -1]]
    if border.mean() > 127:                                   # light drawing on dark bg
        bw = 255 - bw
    bw = cv2.morphologyEx(bw, cv2.MORPH_OPEN, np.ones((2, 2), np.uint8))
    fg = bw > 0
    dist = cv2.distanceTransform(bw, cv2.DIST_L2, 3)
    thick = np.percentile(dist[fg], 90) * 2 if fg.any() else 0
    if mode == "auto":
        mode = "contour" if thick > 0.04 * max(bw.shape) else "skeleton"
    if mode == "contour":
        cs, _ = cv2.findContours(bw, cv2.RETR_LIST, cv2.CHAIN_APPROX_NONE)
        polys = [np.vstack([c[:, 0, :], c[:1, 0, :]]).astype(float) for c in cs if len(c) > 8]
    else:
        polys = trace_skeleton(skeletonize(fg))
    return [np.c_[p[:, 0], -p[:, 1]] for p in polys]


def trace_skeleton(sk):
    """skeleton bool image -> list of pixel polylines (x, y)"""
    H, W = sk.shape
    pts = set(zip(*np.nonzero(sk)))
    nb = [(-1, -1), (-1, 0), (-1, 1), (0, -1), (0, 1), (1, -1), (1, 0), (1, 1)]

    def neigh(p):
        return [(p[0] + a, p[1] + b) for a, b in nb if (p[0] + a, p[1] + b) in pts]

    deg = {p: len(neigh(p)) for p in pts}
    nodes = {p for p, d in deg.items() if d != 2}
    used = set()
    polys = []

    def walk(a, b):
        path = [a, b]
        used.add(frozenset((a, b)))
        prev, cur = a, b
        while cur not in nodes:
            nxt = [q for q in neigh(cur) if q != prev and frozenset((cur, q)) not in used]
            if not nxt:
                break
            used.add(frozenset((cur, nxt[0])))
            prev, cur = cur, nxt[0]
            path.append(cur)
            if cur == a:
                break
        return path

    for n in nodes:
        for q in neigh(n):
            if frozenset((n, q)) not in used:
                polys.append(walk(n, q))
    for p in pts:                                               # pure loops (no nodes)
        for q in neigh(p):
            if frozenset((p, q)) not in used:
                polys.append(walk(p, q))
    return [np.array([(c, r) for r, c in pl], float) for pl in polys if len(pl) > 2]


# ----------------------------------------------------------------------------- geometry
def fit(polys, w_mm, h_mm, center=(0.0, 0.0)):
    allp = np.vstack(polys)
    lo, hi = allp.min(0), allp.max(0)
    size = np.maximum(hi - lo, 1e-9)
    s = min(w_mm / size[0], h_mm / size[1])
    mid = (lo + hi) / 2
    return [(p - mid) * s + np.asarray(center) for p in polys]


def rdp(p, eps):
    if len(p) < 3:
        return p
    a, b = p[0], p[-1]
    ab = b - a
    n = np.linalg.norm(ab)
    if n < 1e-12:
        d = np.linalg.norm(p - a, axis=1)
    else:
        d = np.abs(np.cross(ab, p - a)) / n
    i = int(np.argmax(d))
    if d[i] > eps:
        return np.vstack([rdp(p[:i + 1], eps)[:-1], rdp(p[i:], eps)])
    return np.vstack([a, b])


def length(p):
    return float(np.linalg.norm(np.diff(p, axis=0), axis=1).sum()) if len(p) > 1 else 0.0


def join_touching(polys, tol):
    polys = [np.asarray(p, float) for p in polys]
    changed = True
    while changed:
        changed = False
        for i in range(len(polys)):
            for j in range(len(polys)):
                if i == j:
                    continue
                a, b = polys[i], polys[j]
                if np.linalg.norm(a[0] - a[-1]) < tol or np.linalg.norm(b[0] - b[-1]) < tol:
                    continue                                    # keep closed loops separate
                for ra in (False, True):
                    for rb in (False, True):
                        A = a[::-1] if ra else a
                        B = b[::-1] if rb else b
                        if np.linalg.norm(A[-1] - B[0]) < tol:
                            polys[i] = np.vstack([A, B[1:]])
                            polys.pop(j)
                            changed = True
                            break
                    if changed:
                        break
                if changed:
                    break
            if changed:
                break
    return polys


def cleanup(polys, simplify=0.1, join_tol=0.6, dot_len=1.0, min_len=0.3):
    out = []
    for p in polys:
        p = np.asarray(p, float)
        keep = np.r_[True, np.linalg.norm(np.diff(p, axis=0), axis=1) > 1e-6]
        p = p[keep]
        if len(p) < 2:
            continue
        p = rdp(p, simplify)
        out.append(p)
    out = join_touching(out, join_tol)
    res = []
    for p in out:
        L = length(p)
        if L < min_len and len(out) > 1 and False:
            continue
        if L < dot_len:                                         # tiny -> a dot (short dab)
            c = p.mean(0)
            res.append(np.array([c - (0.3, 0), c + (0.3, 0)]))
        else:
            res.append(p)
    return res


# ----------------------------------------------------------------------------- preview
def render_preview(polys, fn, line_mm=LINE_MM, box=None, px_per_mm=8, title=None):
    from PIL import Image, ImageDraw
    allp = np.vstack(polys)
    lo, hi = allp.min(0) - 8, allp.max(0) + 8
    if box is not None:
        lo = np.minimum(lo, [box[0] - 3, box[2] - 3]); hi = np.maximum(hi, [box[1] + 3, box[3] + 3])
    W, H = ((hi - lo) * px_per_mm).astype(int)
    im = Image.new("RGB", (int(W), int(H) + (24 if title else 0)), "white")
    d = ImageDraw.Draw(im)
    oy = 24 if title else 0

    def tp(q):
        return ((q[0] - lo[0]) * px_per_mm, oy + (hi[1] - q[1]) * px_per_mm)

    if box is not None:
        d.rectangle([tp((box[0], box[3])), tp((box[1], box[2]))], outline=(200, 200, 255), width=2)
    r = line_mm * px_per_mm / 2
    for p in polys:
        pts = [tp(q) for q in p]
        d.line(pts, fill="black", width=int(2 * r), joint="curve")
        for q in (pts[0], pts[-1]):
            d.ellipse([q[0] - r, q[1] - r, q[0] + r, q[1] + r], fill="black")
    if title:
        from PIL import ImageFont
        try:
            font = ImageFont.truetype("C:/Windows/Fonts/msyh.ttc", 15)   # CJK-capable
        except OSError:
            font = None
        d.text((6, 3), title, fill=(80, 80, 80), font=font)
    im.save(fn)
    return fn
