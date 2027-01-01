"""Move to the folded rest pose (where the arm sits stably unpowered) and release
arm joints 1-5 to let the servos cool. Gripper (6) keeps holding the pen."""
import time
import numpy as np
from plotter import Plotter
from ik import TICK2RAD

REST = {1: 2052, 2: 1214, 3: 2859, 4: 904, 5: 1130}


def go_rest(pl):
    # lift first, then joint-space move to rest
    p = pl.pos
    if p[2] < pl.z_paper(*p[:2]) + pl.lift - 0.001:
        pl.line_to([p[0], p[1], pl.z_paper(*p[:2]) + pl.lift], 0.03)
    pl.arm.set_torque_limit(4, 1000)
    pl.arm.restore_gains()
    pl.arm.move(REST, max_speed=250)
    time.sleep(0.8)
    pl.arm.disable([1, 2, 3, 4, 5])
    time.sleep(1.0)
    print("released at", pl.arm.read_pos(), "temps", pl.arm.read_temp())


if __name__ == "__main__":
    pl = Plotter()
    try:
        pl.start()
        go_rest(pl)
    finally:
        pl.close()
