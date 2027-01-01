"""In-air test of stroke-end overshoot: draw 20 mm lines (4 directions) 12 mm ABOVE the
paper and measure, with the encoders, how far the pen goes past the endpoint during the
end dwell + first 4.5 mm of lift (= where the compressed pen would still touch).
Runs the arm when executed; ends at rest. Usage: python lift_test.py [reps]"""
import sys
import time
import numpy as np

CONFIGS = {
    "C_dwell_kp":    dict(end_dwell=0.25, lift_kp=0.5, lift_ki=0.25),
    "D_kp1":         dict(end_dwell=0.15, lift_kp=1.0, lift_ki=0.3),
    "E_kp08_ki04":   dict(end_dwell=0.30, lift_kp=0.8, lift_ki=0.4),
}
DIRS = {"-x": (-1, 0), "+x": (1, 0), "-y": (0, -1), "+y": (0, 1)}


def tail_metrics(rows, end, d, zd):
    R = np.array(rows)
    T, A = R[:, 0:3], R[:, 6:9]
    i_end = np.where((np.linalg.norm(T[:, :2] - end, axis=1) < 1e-7) & (T[:, 2] < zd + 1e-6))[0]
    after = np.arange(i_end[0], len(T)) if len(i_end) else np.arange(len(T))
    after = after[T[after, 2] <= zd + 0.0045]
    rel = (A[after, :2] - end) * 1000
    along = rel @ np.asarray(d, float)
    lag0 = along[0]
    return lag0, along.max(), np.abs(rel).max(axis=0)


if __name__ == "__main__":
    from plotter import Plotter
    from arm import SafetyStop
    from probe2 import WRIST_TL
    from rest import go_rest
    reps = int(sys.argv[1]) if len(sys.argv) > 1 else 2
    pl = Plotter()
    pl.closed_loop = True
    pl.I = None
    z_paper = pl.z_paper(0.19, 0.0)
    pl.plane = {"a": z_paper + 0.012, "b": 0.0, "c": 0.0}   # everything 12 mm higher: in the air
    pl.surface = None
    pl.lift = 0.008
    zd = pl.plane["a"] - pl.press
    C = np.array([0.19, 0.0])
    res = {k: {dn: [] for dn in DIRS} for k in CONFIGS}
    try:
        pl.start()
        pl.arm.set_torque_limit(4, WRIST_TL)
        for r in range(reps):
            for name, cfg in CONFIGS.items():
                for k_, v in cfg.items():
                    setattr(pl, k_, v)
                for dn, d in DIRS.items():
                    d = np.array(d, float)
                    end = C + 0.004 * d          # small offset so ends differ per direction
                    start = end - 0.020 * d
                    pl.log = []
                    pl.stroke([start, end])
                    lag0, over, absmax = tail_metrics(pl.log, end, d, zd)
                    res[name][dn].append(over)
                    print(f"rep{r} {name:11s} {dn}: lag at stop {lag0:+.2f} mm, max past end {over:+.2f} mm, "
                          f"max |dev| x {absmax[0]:.2f} y {absmax[1]:.2f}", flush=True)
                    pl.log = None
        print("\nmean max-past-end (mm):")
        for name in CONFIGS:
            print(f"  {name:11s} " + "  ".join(f"{dn}:{np.mean(v):+.2f}" for dn, v in res[name].items()))
        go_rest(pl)
    except SafetyStop as e:
        print("SAFETY STOP", e)
    finally:
        try:
            pl.arm.restore_gains()
        except Exception:
            pass
        pl.close()
