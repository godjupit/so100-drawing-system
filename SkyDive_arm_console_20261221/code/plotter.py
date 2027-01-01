"""Cartesian pen plotter on top of Arm + PenIK.

Paper model: z_paper(x, y) = a + b*x + c*y   (model/world metres, see ik.py)
Pen-down height = z_paper - press ; pen-up height = z_paper + lift
"""
import time
import json
import os
import numpy as np
from arm import Arm, SafetyStop
from ik import PenIK, load_cal, save_cal

HERE = os.path.dirname(os.path.abspath(__file__))
X0 = 0.29  # centre x used by the quadratic paper surface


class Plotter:
    def __init__(self, arm=None, cal=None, hz=50):
        self.cal = cal or load_cal()
        self.arm = arm or Arm()
        self.ik = PenIK(self.cal)
        self.hz = hz
        pl = self.cal.get("plane", {"a": -0.086, "b": 0.0, "c": 0.0})
        self.plane = pl
        self.surface = self.cal.get("surface")
        self.x0 = self.cal.get("surface_x0", X0)
        self.center = tuple(self.cal.get("center", (0.27, 0.0)))
        self.press = self.cal.get("press", 0.002)
        self.lift = self.cal.get("lift", 0.012)
        self.draw_speed = self.cal.get("draw_speed", 0.025)   # m/s
        self.travel_speed = self.cal.get("travel_speed", 0.06)
        self.pos = None  # current commanded pen xyz

    # ---------------------------------------------------------------
    def z_paper(self, x, y):
        s = self.surface
        if s is not None:
            X, Y = x - self.x0, y
            return s[0] + s[1] * X + s[2] * Y + s[3] * X * X + s[4] * Y * Y + s[5] * X * Y
        p = self.plane
        return p["a"] + p["b"] * x + p["c"] * y

    def start(self):
        self.arm.enable()
        # gripper: hold at a fixed absolute goal slightly closed (lower ticks = closing)
        # so the pen is clamped firmly; absolute (not relative) so it never creeps.
        if "grip_goal" not in self.cal:
            self.cal["grip_goal"] = int(self.arm.read_pos([6])[6]) - 8
            save_cal(self.cal)
        self.arm.send({6: self.cal["grip_goal"]})
        # figure out current pen position from the present joint state
        cur = self.arm.read_pos([1, 2, 3, 4])
        q = np.array([cur[i] for i in (1, 2, 3, 4)]) * 2 * np.pi / 4096
        p, a = self.ik.fk(q)
        self.ik.q_last = q
        self.pos = p
        # not in pen-down drawing posture (e.g. coming from rest)? joint-space move to hover
        ps = self.cal.get("pitch_sum")
        bad_pose = (abs(sum(cur[i] for i in (2, 3, 4)) - ps) > 30) if ps is not None             else abs(a[2] - self.cal.get("approach_z", 0.0)) > 0.05
        if bad_pose or p[2] > self.z_paper(*p[:2]) + 0.10:
            self.goto_hover()
        return self.pos

    def goto_hover(self, x=None, y=None, h=None):
        if h is None:
            h = self.cal.get("hover_h", 0.05)
        if x is None:
            x, y = self.center
        z = self.z_paper(x, y) + h
        self.ik.q_last = None
        t, err = self.ik.ticks([x, y, z])
        if err > 1.0:
            raise ValueError("hover unreachable")
        self.arm.move({i: t[i] for i in (1, 2, 3, 4, 5)}, max_speed=250)
        time.sleep(0.5)
        self.pos = np.array([x, y, z])

    def _goto_seq(self, xyz_list):
        seq = []
        for p in xyz_list:
            t, err = self.ik.ticks(p)
            if err > 1.5:
                raise ValueError(f"unreachable point {p} err={err:.1f}mm")
            seq.append({i: t[i] for i in (1, 2, 3, 4)})
        return seq

    def line_to(self, xyz, speed):
        xyz = np.asarray(xyz, float)
        d = np.linalg.norm(xyz - self.pos)
        n = max(2, int(np.ceil(d / speed * self.hz)))
        pts = [self.pos + (xyz - self.pos) * s for s in np.linspace(0, 1, n + 1)[1:]]
        if self.closed_loop:
            self._run_closed(pts)
        else:
            self.arm.stream(self._goto_seq(pts), hz=self.hz)
        self.pos = xyz

    def path(self, pts, speed):
        """polyline through 3-D points at constant speed"""
        pts = [np.asarray(p, float) for p in pts]
        dense = []
        cur = self.pos
        step = speed / self.hz
        for p in pts:
            d = np.linalg.norm(p - cur)
            n = max(1, int(np.ceil(d / step)))
            dense += [cur + (p - cur) * s for s in np.linspace(0, 1, n + 1)[1:]]
            cur = p
        if self.closed_loop:
            self._run_closed(dense)
        else:
            if self.log is not None:
                self._run_logged_open(dense)
            else:
                self.arm.stream(self._goto_seq(dense), hz=self.hz)
        self.pos = cur

    # ---- closed-loop XY correction (outer integral loop on true pen position) ----
    closed_loop = False
    servo_speed = False    # send per-joint goal speed with each goal
    speed_factor = 1.3
    min_speed = 30         # ticks/s
    ki = 0.12          # integral gain per cycle (slow: tracks bias, not stick-slip)
    ki_xy = None       # optional per-axis gains np.array([kx, ky])
    i_band = 0.004     # correction allowed +-4 mm around the learned bias I_init
    log = None         # list to append (target, cmd, actual) rows, or None

    def actual_pen(self):
        p = self.arm.bus.positions_fast([1, 2, 3, 4])
        q = np.array([p[i] for i in (1, 2, 3, 4)]) * 2 * np.pi / 4096
        return self.ik.fk(q)[0]

    # learned from cat_log.npy: steady radial sag bias, and friction lag along motion direction
    I_init = (0.0049, -0.0005)
    FF_G = np.array([[0.36, -0.15], [0.25, 1.51]]) * 1e-3   # m per unit direction (rows: x, y)

    def _run_closed(self, dense, force_int=False, kp=0.0, ki=None):
        """force_int: integrate even if the target is still (end dwell).
        kp: proportional XY term on the last measured error (fast hold during lift)."""
        if not hasattr(self, "I") or self.I is None:
            self.I = np.array(self.I_init, float)
        e_last = np.zeros(2)
        t0 = time.perf_counter()
        prev_target = None
        prev_t = None
        last = self.pos
        for k, tgt in enumerate(dense, 1):
            v = tgt[:2] - last[:2]
            mv = np.linalg.norm(tgt - last)   # 3-D target motion (pen up/down counts)
            last = tgt
            sp = np.linalg.norm(v)
            ff = np.zeros(2)
            if sp > 1e-6:
                down = tgt[2] < self.z_paper(*tgt[:2]) + 0.002
                ff = self.FF_G @ (v / sp) * (1.0 if down else 0.5)
            pk = kp * e_last
            cmd = np.array([tgt[0] + self.I[0] + ff[0] + pk[0], tgt[1] + self.I[1] + ff[1] + pk[1], tgt[2]])
            t, err = self.ik.ticks(cmd)
            if err > 1.5:
                raise ValueError(f"unreachable {cmd}")
            if self.servo_speed and prev_t is not None:
                # goal + matching per-joint speed: servo interpolates internally (no stop-go)
                g = {}
                for i in (1, 2, 3, 4):
                    v = abs(t[i] - prev_t[i]) * self.hz * self.speed_factor
                    g[i] = (t[i], int(np.clip(v, self.min_speed, 3000)))
                self.arm.send_with_speed(g)
            else:
                self.arm.send({i: t[i] for i in (1, 2, 3, 4)})
            prev_t = t
            dt = t0 + k / self.hz - time.perf_counter()
            if dt > 0:
                time.sleep(dt)
            act = self.actual_pen()
            ref = prev_target if prev_target is not None else tgt
            e = ref[:2] - act[:2]
            e_last = e
            kiv = ki if ki is not None else (self.ki_xy if self.ki_xy is not None else self.ki)
            if mv > 1e-6 or force_int:
                # integrate only while the target moves: a stuck joint at a standstill
                # otherwise winds the correction up and it jumps when it breaks free
                lo = np.array(self.I_init) - self.i_band
                hi = np.array(self.I_init) + self.i_band
                self.I = np.clip(self.I + kiv * e, lo, hi)
            prev_target = tgt
            if self.log is not None:
                self.log.append([*tgt, *cmd, *act])
            if k % 25 == 0:
                self.arm.check()

    def _run_logged_open(self, dense):
        seq = self._goto_seq(dense)
        t0 = time.perf_counter()
        for k, (tgt, g) in enumerate(zip(dense, seq), 1):
            self.arm.send(g)
            dt = t0 + k / self.hz - time.perf_counter()
            if dt > 0:
                time.sleep(dt)
            act = self.actual_pen()
            self.log.append([*tgt, *tgt, *act])

    # ---------------------------------------------------------------
    def up_at(self, x, y):
        return np.array([x, y, self.z_paper(x, y) + self.lift])

    def down_at(self, x, y):
        return np.array([x, y, self.z_paper(x, y) - self.press])

    def travel(self, x, y):
        """lift, move above (x,y)"""
        if self.pos[2] < self.z_paper(*self.pos[:2]) + self.lift - 1e-4:
            self.line_to(self.up_at(*self.pos[:2]), self.travel_speed * 0.5)
        self.line_to(self.up_at(x, y), self.travel_speed)

    slow_zone = 0.004    # m above pen-down height where pen-down / pen-up runs slowly
    slow_speed = 0.012   # m/s
    # stroke-end hold (in-air test lift_test.py: -x overshoot 1.8 -> ~1.0 mm; higher gains oscillate)
    end_dwell = 0.25     # s, pen-down hold at each stroke end
    # 12-21: approaching pen-down from above, joints 2-4 stop short (stiction) and stay there
    # through strokes that only turn joint 1 (left-right lines): those ran 1-2 mm shallower
    # (encoder FK) than front-back lines -> faint window bar / missing chimney top. Dipping
    # down_dip below and coming back up leaves them on the low side. 0 = off (ladder uses 0).
    down_dip = 0.0
    lift_kp = 0.5        # proportional XY gain during end dwell + slow lift
    lift_ki = 0.25       # integral gain during end dwell + slow lift

    def stroke(self, xy, z_override=None):
        """draw a polyline given as list of (x, y) in metres"""
        xy = np.asarray(xy, float)
        self.travel(*xy[0])
        def zd(x, y):
            return z_override if z_override is not None else self.z_paper(x, y) - self.press
        # pen down (no hover pause: pausing let the correction wind up); last 5 mm slow
        z0 = zd(*xy[0])
        self.line_to([xy[0, 0], xy[0, 1], z0 + self.slow_zone], 0.015)
        self.line_to([xy[0, 0], xy[0, 1], z0], self.slow_speed)
        if self.down_dip > 0:       # come back UP to z0: joints 2-4 then stick low, not high
            self.line_to([xy[0, 0], xy[0, 1], z0 - self.down_dip], self.slow_speed)
            self.line_to([xy[0, 0], xy[0, 1], z0], self.slow_speed)
        self.path([[x, y, zd(x, y)] for x, y in xy[1:]], self.draw_speed)
        # pen up: first mm slow with the XY loop active (lift used to drift 3 mm -> hooks)
        ze = zd(*xy[-1])
        end = np.array([xy[-1, 0], xy[-1, 1], ze])
        if self.end_dwell > 0:      # let the along-track lag catch up while the pen is ON the endpoint
            self._run_closed([end] * int(self.end_dwell * self.hz), force_int=True, kp=self.lift_kp, ki=self.lift_ki)
        self._lift_closed(end, ze + self.slow_zone, self.slow_speed)
        self.line_to(self.up_at(*xy[-1]), 0.03)

    def _lift_closed(self, end, z_to, speed):
        p0 = np.asarray(end, float)
        p1 = np.array([p0[0], p0[1], z_to])
        n = max(2, int(np.ceil(np.linalg.norm(p1 - p0) / speed * self.hz)))
        pts = [p0 + (p1 - p0) * s for s in np.linspace(0, 1, n + 1)[1:]]
        if self.closed_loop:
            self._run_closed(pts, kp=self.lift_kp, ki=self.lift_ki)
        else:
            self.arm.stream(self._goto_seq(pts), hz=self.hz)
        self.pos = p1

    def park(self, x=0.27, y=0.0, z=0.03):
        self.travel(*self.pos[:2]) if self.pos[2] < self.z_paper(*self.pos[:2]) + self.lift else None
        self.line_to([x, y, z], self.travel_speed)

    def close(self):
        self.arm.close()


def run_safely(fn):
    pl = Plotter()
    try:
        pl.start()
        fn(pl)
    except SafetyStop as e:
        cur = pl.arm.read_pos()
        pl.arm.send({i: cur[i] for i in (1, 2, 3, 4, 5)})
        print("SAFETY STOP:", e)
        # try to lift straight up a bit
        try:
            q = np.array([cur[i] for i in (1, 2, 3, 4)]) * 2 * np.pi / 4096
            p, _ = pl.ik.fk(q)
            pl.pos = p
            pl.line_to(p + [0, 0, 0.02], 0.02)
        except Exception as e2:
            print("lift failed", e2)
    finally:
        pl.close()
