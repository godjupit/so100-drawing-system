"""Simple test pattern: 40 mm square + r=15 mm circle at the paper centre, then rest.
Runs the arm when executed."""
if __name__ == "__main__":
    import sys
    from drawing import draw_paths_mm, circle
    from plotter import Plotter
    from rest import go_rest
    tag = sys.argv[1] if len(sys.argv) > 1 else "v1"
    sq = [(-20, -20), (20, -20), (20, 20), (-20, 20), (-20, -20)]
    draw_paths_mm([sq, circle(15)], log_file=f"sqc_{tag}.npy")
    pl = Plotter()
    try:
        pl.start()
        go_rest(pl)
    finally:
        pl.close()
