"""Simple house (~54 x 56 mm): body, roof, door, window, chimney (5 straight-line strokes).
`python house.py preview` saves house_preview.png only; `python house.py run [tag]` moves the arm."""
import sys
import numpy as np


def house_paths():
    body = [(-22, -30), (22, -30), (22, 2), (-22, 2), (-22, -30)]
    roof = [(-27, 2), (0, 26), (27, 2)]
    door = [(4, -30), (4, -11), (15, -11), (15, -30)]
    window = [(-19, -18), (-5, -18), (-5, -4), (-19, -4), (-19, -18)]   # 14 mm: a ~4.5 mm line needs room
    # chimney sits on the right roof slope: v = 26 - u * 24/27
    chimney = [(11, 26 - 11 * 24 / 27), (11, 23), (19, 23), (19, 26 - 19 * 24 / 27)]
    # shifted 2 mm toward the robot: keeps the roof apex further from the wrist limit
    return [np.array(p, float) - (0, 2) for p in (body, roof, door, window, chimney)]


if __name__ == "__main__":
    mode = sys.argv[1] if len(sys.argv) > 1 else "preview"
    if mode == "preview":
        import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
        fig, ax = plt.subplots(figsize=(4, 4))
        for p in house_paths():
            ax.plot(p[:, 0], p[:, 1], "k-", lw=3, solid_capstyle="round")
        ax.set_aspect("equal"); ax.set_title("house, mm (up = away from robot)")
        plt.savefig("house_preview.png", dpi=80)
    elif mode == "run":
        from drawing import draw_paths_mm
        from plotter import Plotter
        from rest import go_rest
        tag = sys.argv[2] if len(sys.argv) > 2 else "v1"
        draw_paths_mm(house_paths(), log_file=f"house_{tag}.npy")
        pl = Plotter()
        try:
            pl.start()
            go_rest(pl)
        finally:
            pl.close()
