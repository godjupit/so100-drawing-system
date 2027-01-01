"""Automatic paper-surface calibration.
1) coarse descent at the centre (stops ~2-3 mm after contact)
2) fine descents around the prediction on a 3x3 grid, hinge fit of joint errors
3) fit z = a + b*X + c*Y + d*X^2 + e*Y^2 + f*X*Y  (X = x - 0.29, Y = y), save
Usage: python calibrate_plane.py [z_start]
NOTE: runs the arm when executed; only import design() from it via main guard."""
import sys
import numpy as np

XS = (0.24, 0.29, 0.34)
YS = (-0.055, 0.0, 0.055)
SITES = [(x, y) for i, x in enumerate(XS) for y in (YS if i % 2 == 0 else YS[::-1])]


def design(P, quad, x0):
    X, Y = P[:, 0] - x0, P[:, 1]
    cols = [np.ones(len(P)), X, Y]
    if quad:
        cols += [X * X, Y * Y, X * Y]
    return np.column_stack(cols)


def main(z_start, z_floor=-0.115):
    from plotter import Plotter
    from probe2 import descend, analyse, coarse2, WRIST_TL
    from ik import load_cal, save_cal
    from arm import SafetyStop
    cal0 = load_cal()
    C = tuple(cal0.get("center", (0.29, 0.0)))
    dx, dy = cal0.get("grid_half", (0.05, 0.055))
    XS = (C[0] - dx, C[0], C[0] + dx)
    YS = (-dy, 0.0, dy)
    SITES = [(x, y) for i, x in enumerate(XS) for y in (YS if i % 2 == 0 else YS[::-1])]
    pl = Plotter()
    pts = []
    try:
        pl.start()
        pl.arm.set_torque_limit(4, WRIST_TL)
        zc0, rec = coarse2(pl, *C, z_start, z_floor)
        np.save("coarse_centre.npy", np.array(rec))
        for r in rec[-12:]:
            print("  z=%+.4f e2=%+5.1f e3=%+5.1f e4=%+5.1f dz=%+5.2f" % tuple(r), flush=True)
        print("coarse centre contact ~", zc0, flush=True)
        if zc0 is None:
            raise SystemExit("no contact found in coarse pass")
        coef = np.array([zc0, -0.035, 0.0])
        for (x, y) in SITES:
            zp = float((design(np.array([[x, y]]), False, C[0]) @ coef)[0])
            rec = descend(pl, x, y, zp + 0.012, zp - 0.005)
            np.save(f"desc_{x:.3f}_{y:+.3f}.npy", rec)
            res = analyse(rec, verbose=False)
            zc = res["comb"][0]
            print(f"site ({x:.3f},{y:+.3f}) pred={zp:+.4f} contact={zc:+.4f}  joints="
                  + " ".join(f"{res[k][0]:+.4f}" for k in ("e2", "e3", "e4")), flush=True)
            pts.append((x, y, zc))
            if len(pts) >= 3:
                P = np.array(pts)
                coef, *_ = np.linalg.lstsq(design(P, False, C[0]), P[:, 2], rcond=None)
        pl.line_to([C[0], C[1], zc0 + 0.04], 0.05)
    except SafetyStop as e:
        print("SAFETY", e)
    finally:
        temps = pl.arm.read_temp()
        pl.close()
        print("temps", temps)

    P = np.array(pts)
    cal = load_cal()
    for quad in (False, True):
        A = design(P, quad, C[0])
        sol, *_ = np.linalg.lstsq(A, P[:, 2], rcond=None)
        res = A @ sol - P[:, 2]
        print(("quadratic" if quad else "plane    "), "coef", sol.round(5),
              " residuals mm:", (res * 1000).round(2), " rms", round(float(np.sqrt((res ** 2).mean()) * 1000), 2))
    cal["surface"] = [float(v) for v in sol]
    cal["surface_x0"] = C[0]
    cal["plane_points"] = P.tolist()
    save_cal(cal)
    print("saved quadratic surface.")


if __name__ == "__main__":
    main(float(sys.argv[1]) if len(sys.argv) > 1 else -0.060,
         float(sys.argv[2]) if len(sys.argv) > 2 else -0.115)
