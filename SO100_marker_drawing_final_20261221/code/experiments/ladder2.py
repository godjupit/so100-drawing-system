"""second ladder pass with per-site z ranges"""
from plotter import run_safely
from ladder import rung_y, LEN, N
SITES2 = {"far_right": (0.34, -0.045, -0.0900), "far_left": (0.34, 0.045, -0.0900), "center": (0.29, 0.0, -0.0830)}
DZ = 0.0025

def ladders(pl):
    for name, (cx, cy, z0) in SITES2.items():
        print("site", name)
        pl.plane = {"a": z0, "b": 0, "c": 0}; pl.surface = None
        for k in range(N):
            z = z0 - DZ * k
            pl.stroke([(cx - LEN / 2, rung_y(cy, k)), (cx + LEN / 2, rung_y(cy, k))], z_override=z)
    pl.line_to([0.29, 0.0, -0.06], 0.05)

if __name__ == "__main__":
    run_safely(ladders)
