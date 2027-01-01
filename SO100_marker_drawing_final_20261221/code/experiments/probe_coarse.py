"""Coarse contact search at one site (axial pen mount). Runs the arm when executed.
Usage: python probe_coarse.py x y z_hi z_floor"""
import sys
import numpy as np

if __name__ == "__main__":
    from plotter import Plotter
    from probe2 import coarse2, WRIST_TL
    from arm import SafetyStop
    x, y, zh, zl = (float(v) for v in sys.argv[1:5])
    pl = Plotter()
    try:
        pl.start()
        pl.arm.set_torque_limit(4, WRIST_TL)
        zc, rec = coarse2(pl, x, y, zh, zl)
        np.save(f"coarse_{x:.3f}_{y:+.3f}.npy", rec)
        for r in rec:
            print("z=%+.4f e2=%+5.1f e3=%+5.1f e4=%+5.1f  act-cmd=%+5.2fmm" % tuple(r))
        print("contact ~", zc)
    except SafetyStop as e:
        print("SAFETY", e)
    finally:
        print("temps", pl.arm.read_temp())
        pl.close()
