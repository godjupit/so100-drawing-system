"""Enable torque and move slowly to a hover pose above the paper."""
import sys
import numpy as np
from arm import Arm, SafetyStop
from ik import PenIK, load_cal, save_cal, estimate_pen_offset_from_photo, pen_tip, TICK2RAD

x = float(sys.argv[1]) if len(sys.argv) > 1 else 0.27
z = float(sys.argv[2]) if len(sys.argv) > 2 else 0.04

arm = Arm()
now = arm.read_pos()
print("present:", now)
cal = load_cal()
if cal["pen_offset_g"] is None:
    cal["pen_offset_g"] = estimate_pen_offset_from_photo(now).tolist()
    cal["approach_z"] = -0.25
    save_cal(cal)
ik = PenIK(cal)
target, err = ik.ticks([x, 0, z])
print("target:", {k: int(v) for k, v in target.items()}, "ik err mm", round(err, 2))
assert err < 1.0

# path sanity check with the ACTUAL start pose
for s in np.linspace(0, 1, 21):
    q = np.array([now[i] + (target[i] - now[i]) * s for i in range(1, 6)]) * TICK2RAD
    p, _ = pen_tip(q, np.array(cal["pen_offset_g"]))
    if p[2] < z - 0.005:
        sys.exit(f"path dips too low at s={s:.2f}: pen z={p[2]:.3f}; aborting")

try:
    arm.enable()
    print("loads at start:", arm.read_load())
    arm.move(target, max_speed=250, on_step=None)
    arm.settle(0.8)
    print("arrived. present:", arm.read_pos())
    print("loads:", arm.read_load(), "temps:", arm.read_temp())
except SafetyStop as e:
    cur = arm.read_pos()
    arm.send({i: cur[i] for i in (1, 2, 3, 4, 5)})
    print("SAFETY STOP:", e, "holding at", cur)
finally:
    arm.close()
