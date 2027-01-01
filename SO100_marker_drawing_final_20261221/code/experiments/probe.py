"""Touch-probe: descend pen vertically at (x,y) until contact is detected via
servo load / tracking-error change. Prints a log and the contact height."""
import sys
import time
import json
import numpy as np
from arm import Arm, SafetyStop
from ik import PenIK, load_cal


def probe(arm, ik, x, y, z_start=0.03, z_floor=-0.10, step=0.001, dwell=0.12,
          dload=45, derr=6, verbose=True):
    """returns (z_contact, log). Leaves pen lifted 1cm above contact."""
    t, err = ik.ticks([x, y, z_start])
    arm.move(t, max_speed=250)
    time.sleep(0.5)
    log = []
    hist = []
    z = z_start
    contact = None
    while z > z_floor:
        z -= step
        t, err = ik.ticks([x, y, z])
        if err > 1.0:
            print("unreachable at z", z)
            break
        arm.send(t)
        time.sleep(dwell)
        pos = arm.read_pos([2, 3, 4])
        ld = arm.read_load([2, 3, 4])
        e = {i: arm.goal[i] - pos[i] for i in (2, 3, 4)}
        rec = dict(z=round(z, 4), load=ld, err=e)
        log.append(rec)
        hist.append([ld[2], ld[3], ld[4], e[2], e[3], e[4]])
        if verbose:
            print(f"z={z:+.4f} load={ld} err={e}")
        if len(hist) >= 8:
            H = np.array(hist)
            base = H[-8:-3].mean(axis=0)  # baseline 3..7 mm above
            d = H[-1] - base
            dl = np.abs(d[:3]).max()
            de = np.abs(d[3:]).max()
            # require two consecutive triggering samples
            if dl > dload or de > derr:
                d2 = H[-2] - base
                if np.abs(d2[:3]).max() > dload * 0.6 or np.abs(d2[3:]).max() > derr * 0.6:
                    contact = z + step  # first triggering sample
                    print(f"CONTACT at z≈{contact:+.4f} (dload={dl:.0f}, derr={de:.0f})")
                    break
        if any(abs(v) > 700 for v in ld.values()):
            print("load limit hit")
            contact = z
            break
    # retreat 1 cm above
    zr = (contact if contact is not None else z) + 0.012
    t, _ = ik.ticks([x, y, zr])
    arm.move(t, duration=0.6)
    return contact, log


if __name__ == "__main__":
    x = float(sys.argv[1]) if len(sys.argv) > 1 else 0.27
    y = float(sys.argv[2]) if len(sys.argv) > 2 else 0.0
    zs = float(sys.argv[3]) if len(sys.argv) > 3 else 0.03
    arm = Arm()
    cal = load_cal()
    ik = PenIK(cal)
    try:
        arm.enable()
        zc, log = probe(arm, ik, x, y, z_start=zs)
        with open(f"probe_{x:.3f}_{y:.3f}.json", "w") as f:
            json.dump(dict(x=x, y=y, contact=zc, log=log), f)
        print("RESULT contact z =", zc)
    except SafetyStop as e:
        cur = arm.read_pos()
        arm.send({i: cur[i] for i in (1, 2, 3, 4, 5)})
        print("SAFETY STOP:", e)
    finally:
        arm.close()
