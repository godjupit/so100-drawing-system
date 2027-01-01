"""Simple smiley face (~56 mm): face circle, two small eye circles, smile arc.
`python smiley.py preview` only saves smiley_preview.png; `python smiley.py run [tag]`
moves the arm (draw, then rest)."""
import sys
import numpy as np


def smiley_paths():
    a = np.linspace(0, 2 * np.pi, 97)
    face = np.c_[28 * np.cos(a), 28 * np.sin(a)]
    # eyes as short vertical strokes: a 3.5 mm circle just blots with a ~4 mm marker
    eye_l = np.array([(-10.0, 5.5), (-10.0, 12.5)])
    eye_r = np.array([(10.0, 5.5), (10.0, 12.5)])
    c = np.linspace(np.radians(205), np.radians(335), 25)
    smile = np.c_[17 * np.cos(c), 2 + 17 * np.sin(c)]
    return [face, eye_l, eye_r, smile]


if __name__ == "__main__":
    mode = sys.argv[1] if len(sys.argv) > 1 else "preview"
    if mode == "preview":
        import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
        fig, ax = plt.subplots(figsize=(4, 4))
        for p in smiley_paths():
            ax.plot(p[:, 0], p[:, 1], "k-", lw=3)
        ax.set_aspect("equal"); ax.set_title("smiley, mm (up = away from robot)")
        plt.savefig("smiley_preview.png", dpi=80)
    elif mode == "run":
        from drawing import draw_paths_mm
        from plotter import Plotter
        from rest import go_rest
        tag = sys.argv[2] if len(sys.argv) > 2 else "v1"
        draw_paths_mm(smiley_paths(), log_file=f"smiley_{tag}.npy")
        pl = Plotter()
        try:
            pl.start()
            go_rest(pl)
        finally:
            pl.close()
