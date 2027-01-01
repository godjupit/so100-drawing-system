"""Forward kinematics of SO-100 from bambot URDF.
Joint angle (rad) in URDF = servo_ticks * 2*pi / 4096  (bambot convention, after its homing calibration).
All coordinates are expressed in the 'base' link frame, then re-expressed in a
user-friendly frame: origin at the pan axis, z up.
"""
import numpy as np

TICK2RAD = 2 * np.pi / 4096


def rpy_mat(r, p, y):
    cr, sr, cp, sp, cy, sy = np.cos(r), np.sin(r), np.cos(p), np.sin(p), np.cos(y), np.sin(y)
    Rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    Ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    Rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return Rz @ Ry @ Rx


def T(xyz, rpy):
    M = np.eye(4)
    M[:3, :3] = rpy_mat(*rpy)
    M[:3, 3] = xyz
    return M


def Rz(q):
    M = np.eye(4)
    c, s = np.cos(q), np.sin(q)
    M[:2, :2] = [[c, -s], [s, c]]
    return M


# chain from URDF (origin xyz, rpy) — all revolute about local z
J_ROT = T([-0.124202, -0.168068, 0.0948817], [3.14159, 0, 0])
J_PITCH = T([-0.0303992, -0.0182778, -0.0542], [-1.5708, 1.5692, 0])
J_ELBOW = T([-0.11257, -0.028, 0], [0, 0, 4.71239])
J_WPITCH = T([-0.1349, 0.0052, 0], [0, 0, 1.57079])
J_WROLL = T([0, -0.0611, 0.0181], [1.5708, 3.1902695, 3.14159])
F_GRIP = T([-0.0079, -0.000218121, -0.0981274], [0, 1.5708, 0])

# world frame: base link, origin moved to pan axis on the ground-ish
PAN_ORIGIN = np.array([-0.124202, -0.168068, 0.0948817])


def fk_frames(q):
    """q: 5 joint angles (rad) for ids 1..5. returns dict of 4x4 transforms in base frame"""
    f = {}
    M = J_ROT @ Rz(q[0]); f["shoulder"] = M
    M = M @ J_PITCH @ Rz(q[1]); f["upper_arm"] = M
    M = M @ J_ELBOW @ Rz(q[2]); f["lower_arm"] = M
    M = M @ J_WPITCH @ Rz(q[3]); f["wrist"] = M
    M = M @ J_WROLL @ Rz(q[4]); f["gripper"] = M
    f["tip"] = M @ F_GRIP
    return f


def ticks_to_q(ticks):
    return np.array([ticks[i] * TICK2RAD for i in range(1, 6)])


if __name__ == "__main__":
    import sys
    np.set_printoptions(precision=4, suppress=True)
    ticks = {1: 2052, 2: 1214, 3: 2859, 4: 904, 5: 1130}
    if len(sys.argv) > 1:
        vals = [int(v) for v in sys.argv[1:6]]
        ticks = dict(zip(range(1, 6), vals))
    q = ticks_to_q(ticks)
    f = fk_frames(q)
    for k, M in f.items():
        print(f"{k:10s}", M[:3, 3] - PAN_ORIGIN)
    print("tip z-axis (approach dir):", f["tip"][:3, 2])
