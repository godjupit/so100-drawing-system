"""Teach the pen-perpendicular pose: the user holds the arm with the marker vertical
(tip on the paper). This script locks the arm at its present pose (goal = present,
then torque on: no jump), reads the joints and stores them in taught_pose.json.
Runs the arm (torque on) when executed."""
import json
import os
import time
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))

if __name__ == "__main__":
    from arm import Arm
    from kin import fk_frames, PAN_ORIGIN, TICK2RAD
    arm = Arm()
    try:
        samples = []
        for _ in range(5):
            samples.append(arm.read_pos())
            time.sleep(0.05)
        pos = {i: int(round(np.median([s[i] for s in samples]))) for i in range(1, 7)}
        arm.enable()                       # holds where the user put it
        time.sleep(0.5)
        after = arm.read_pos()
        q = np.array([pos[i] for i in range(1, 6)]) * TICK2RAD
        f = fk_frames(q)
        G = f["gripper"]
        R = G[:3, :3]
        d_g = R.T @ np.array([0.0, 0.0, -1.0])      # world-down expressed in gripper frame
        gz = -R[:, 2]
        elev = np.degrees(np.arctan2(gz[2], np.hypot(gz[0], gz[1])))
        out = {"ticks": pos, "pitch_sum": pos[2] + pos[3] + pos[4], "roll_ticks": pos[5],
               "down_in_gripper": d_g.tolist(), "gripper_axis_elev_deg": float(elev),
               "gripper_origin_w": (G[:3, 3] - PAN_ORIGIN).tolist(),
               "jaw_tip_w": (f["tip"][:3, 3] - PAN_ORIGIN).tolist()}
        json.dump(out, open(os.path.join(HERE, "taught_pose.json"), "w"), indent=2)
        print(json.dumps(out, indent=2))
        print("after lock:", after, "temps", arm.read_temp())
    finally:
        arm.close()
