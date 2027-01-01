"""Pen-tip IK for SO-100 (bambot URDF convention).

World frame W: origin on the pan axis (URDF 'Rotation' joint origin), x forward
(pan=2048 direction), z up, units metres.
Pen tip = fixed offset expressed in the 'gripper' link frame (after wrist roll).
Constraint: gripper approach axis has a prescribed world-z component (0 => gripper
horizontal, pen pointing down when the pen is clamped across the jaws).
"""
import json
import os
import numpy as np
from scipy.optimize import least_squares
from kin import fk_frames, PAN_ORIGIN, TICK2RAD

HERE = os.path.dirname(os.path.abspath(__file__))
CAL_FILE = os.path.join(HERE, "pen_cal.json")

# servo limits (ticks) read from EEPROM (bambot calibration)
LIMITS = {1: (924, 3314), 2: (896, 3251), 3: (1013, 3128), 4: (904, 3127), 5: (191, 4022), 6: (2042, 3508)}
ROLL_TICKS = 1130  # keep wrist roll fixed (pen lies in arm plane)


def default_cal():
    return {
        # pen tip offset in gripper frame (m) – estimated, refined by calibration
        "pen_offset_g": None,
        "roll_ticks": ROLL_TICKS,
        "approach_z": 0.0,
    }


def load_cal():
    cal = default_cal()
    if os.path.exists(CAL_FILE):
        with open(CAL_FILE) as f:
            cal.update(json.load(f))
    return cal


def save_cal(cal):
    with open(CAL_FILE, "w") as f:
        json.dump(cal, f, indent=2)


def q_from_ticks(t):
    return np.asarray(t, float) * TICK2RAD


def ticks_from_q(q):
    return np.asarray(q) / TICK2RAD


def world(p_base):
    return np.asarray(p_base)[:3] - PAN_ORIGIN


def approach_axis(fr):
    """unit vector from gripper origin to jaw tip frame, in base frame"""
    v = fr["tip"][:3, 3] - fr["gripper"][:3, 3]
    return v / np.linalg.norm(v)


def pen_tip(q5, pen_offset_g):
    fr = fk_frames(q5)
    G = fr["gripper"]
    p = G[:3, :3] @ pen_offset_g + G[:3, 3]
    return world(p), fr


def estimate_pen_offset_from_photo(ticks_now):
    """Pose in example1.jpg: gripper pointing up, pen roughly horizontal pointing
    forward, crossing the jaws ~3.7 cm below the jaw tips; tip ~5 cm forward and
    ~2 cm higher than the crossing point."""
    q = q_from_ticks([ticks_now[i] for i in range(1, 6)])
    fr = fk_frames(q)
    jaw_tip_w = world(fr["tip"][:3, 3])
    a = approach_axis(fr)  # ~ world up
    fwd = np.array([1.0, 0, 0])
    fwd = fwd - a * (fwd @ a)
    fwd /= np.linalg.norm(fwd)
    pen_w = jaw_tip_w - 0.017 * a + 0.05 * fwd
    G = fr["gripper"]
    return G[:3, :3].T @ (pen_w + PAN_ORIGIN - G[:3, 3])


class PenIK:
    def __init__(self, cal):
        self.cal = cal
        self.off = np.asarray(cal["pen_offset_g"], float)
        self.roll = cal["roll_ticks"] * TICK2RAD
        self.lo = np.array([LIMITS[i][0] for i in range(1, 5)]) * TICK2RAD
        self.hi = np.array([LIMITS[i][1] for i in range(1, 5)]) * TICK2RAD
        self.q_last = None

    def fk(self, q4):
        q5 = np.r_[q4, self.roll]
        p, fr = pen_tip(q5, self.off)
        return p, approach_axis(fr)

    def solve(self, xyz, approach_z=None, q0=None):
        if approach_z is None:
            approach_z = self.cal.get("approach_z", 0.0)
        xyz = np.asarray(xyz, float)
        if q0 is None:
            q0 = self.q_last if self.q_last is not None else np.array([2048, 1500, 2300, 2048]) * TICK2RAD

        ps = self.cal.get("pitch_sum")   # taught pose: q2+q3+q4 (ticks) fixes the gripper pitch
        if ps is not None:
            ps = ps * TICK2RAD

            def res(q):
                p, a = self.fk(q)
                return np.r_[(p - xyz) * 1000.0, (q[1] + q[2] + q[3] - ps) * 2000.0]
        else:
            def res(q):
                p, a = self.fk(q)
                return np.r_[(p - xyz) * 1000.0, (a[2] - approach_z) * 50.0]

        q0 = np.clip(q0, self.lo + 1e-6, self.hi - 1e-6)
        r = least_squares(res, q0, bounds=(self.lo, self.hi), xtol=1e-10, ftol=1e-10)
        err = np.abs(r.fun[:3]).max()  # mm
        self.q_last = r.x
        return r.x, err

    def ticks(self, xyz, approach_z=None, q0=None):
        q, err = self.solve(xyz, approach_z, q0)
        t = ticks_from_q(q)
        return {1: t[0], 2: t[1], 3: t[2], 4: t[3], 5: self.cal["roll_ticks"]}, err


if __name__ == "__main__":
    np.set_printoptions(precision=4, suppress=True)
    now = {1: 2052, 2: 1214, 3: 2859, 4: 904, 5: 1130}
    off = estimate_pen_offset_from_photo(now)
    print("pen offset (gripper frame):", off)
    cal = default_cal(); cal["pen_offset_g"] = off.tolist()
    ik = PenIK(cal)
    p, a = ik.fk(q_from_ticks([now[i] for i in range(1, 5)]))
    print("current pen tip W:", p, "approach:", a)
    for x in (0.18, 0.22, 0.26, 0.30):
        for z in (0.03, -0.02, -0.06):
            t, e = ik.ticks([x, 0, z])
            print(f"x={x:.2f} z={z:+.2f}  err={e:6.2f}mm  ticks=", {k: int(v) for k, v in t.items()})
