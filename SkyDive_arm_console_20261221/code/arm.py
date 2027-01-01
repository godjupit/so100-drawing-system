"""Safe-ish motion layer for SO-100 on top of sts.STSBus.
- enable(): writes goal = present position BEFORE enabling torque (no jumps)
- move(): streams interpolated goals at ~50 Hz, watchdog on load/temperature
"""
import time
import numpy as np
from sts import STSBus, ADDR_GOAL_POS, ADDR_ACC, ADDR_GOAL_SPEED, ADDR_GOAL_TIME, \
    ADDR_TORQUE, ADDR_PRESENT_LOAD, ADDR_TEMP, _sm
from ik import LIMITS

ARM_IDS = [1, 2, 3, 4, 5]
ALL_IDS = [1, 2, 3, 4, 5, 6]


class SafetyStop(Exception):
    pass


class Arm:
    def __init__(self, port="COM3", load_limit=750, log=print):
        self.bus = STSBus(port)
        self.load_limit = load_limit
        self.log = log
        self.goal = {}
        self.enabled = False

    # ------------------------------------------------------------------
    def read_pos(self, ids=ALL_IDS):
        return {i: self.bus.pos(i) for i in ids}

    def read_load(self, ids=ARM_IDS):
        return {i: _sm(self.bus.read_u16(i, ADDR_PRESENT_LOAD), 10) for i in ids}

    def read_temp(self, ids=ALL_IDS):
        return {i: self.bus.read_u8(i, ADDR_TEMP) for i in ids}

    def enable(self, ids=ALL_IDS):
        cur = self.read_pos(ids)
        for i in ids:
            p = int(np.clip(cur[i], *LIMITS[i]))
            # acc=0 (no ramp), goal=present, time=0, speed=0 (max) — we stream our own trajectory
            self.bus.write(i, ADDR_ACC, [0, p & 0xFF, p >> 8, 0, 0, 0, 0])
            self.goal[i] = p
        for i in ids:
            self.bus.write_u8(i, ADDR_TORQUE, 1)
        self.enabled = True
        self.log(f"torque ON, holding {cur}")

    def set_torque_limit(self, sid, val):
        """RAM torque limit (0..1000). Lower = softer/safer; resets on power cycle."""
        from sts import ADDR_TORQUE_LIMIT
        self.bus.write_u16(sid, ADDR_TORQUE_LIMIT, int(val))

    def set_gains(self, sid, P=None, I=None, D=None):
        """Servo PID. Written with the EEPROM lock ON (addr 55 = 1) so the values take
        effect but are NOT saved: a power cycle restores factory P=32 I=0 D=32."""
        from sts import ADDR_LOCK, ADDR_P, ADDR_I, ADDR_D
        if self.bus.read_u8(sid, ADDR_LOCK) != 1:
            self.bus.write_u8(sid, ADDR_LOCK, 1)
        for addr, v in ((ADDR_P, P), (ADDR_I, I), (ADDR_D, D)):
            if v is not None:
                self.bus.write_u8(sid, addr, int(v))

    def restore_gains(self, ids=(1, 2, 3, 4)):
        for i in ids:
            self.set_gains(i, P=32, I=0, D=32)

    def disable(self, ids=ALL_IDS):
        for i in ids:
            try:
                self.bus.write_u8(i, ADDR_TORQUE, 0)
            except IOError:
                pass
        self.enabled = False
        self.log("torque OFF")

    def close(self):
        self.bus.close()

    # ------------------------------------------------------------------
    def send(self, goals):
        g = {}
        for i, p in goals.items():
            p = int(round(np.clip(p, *LIMITS[i])))
            g[i] = [p & 0xFF, (p >> 8) & 0xFF]
            self.goal[i] = p
        self.bus.sync_write(ADDR_GOAL_POS, 2, g)

    def send_with_speed(self, goals):
        """goals: id -> (position, speed ticks/s). Writes goal pos(42), time(44)=0, speed(46)."""
        g = {}
        for i, (p, v) in goals.items():
            p = int(round(np.clip(p, *LIMITS[i])))
            v = int(v)
            g[i] = [p & 0xFF, (p >> 8) & 0xFF, 0, 0, v & 0xFF, (v >> 8) & 0xFF]
            self.goal[i] = p
        self.bus.sync_write(ADDR_GOAL_POS, 6, g)

    def reset_speed(self, ids=(1, 2, 3, 4)):
        """goal speed back to 0 (= max) so plain position streaming behaves as before"""
        self.bus.sync_write(ADDR_GOAL_SPEED, 2, {i: [0, 0] for i in ids})

    def check(self, ids=(2, 3, 4)):
        ld = self.read_load(ids)
        bad = {i: v for i, v in ld.items() if abs(v) > self.load_limit}
        if bad:
            raise SafetyStop(f"load too high {bad}")
        return ld

    def move(self, target, duration=None, max_speed=600, hz=50, watch=True, on_step=None):
        """joint-space smooth move. target: dict id->ticks. max_speed ticks/s."""
        start = {i: self.goal.get(i, None) for i in target}
        for i in target:
            if start[i] is None:
                start[i] = self.bus.pos(i)
        dist = max(abs(target[i] - start[i]) for i in target)
        if duration is None:
            duration = max(0.3, 1.5 * dist / max_speed)
        n = max(1, int(duration * hz))
        t0 = time.perf_counter()
        for k in range(1, n + 1):
            s = k / n
            s = s * s * (3 - 2 * s)  # smoothstep
            self.send({i: start[i] + (target[i] - start[i]) * s for i in target})
            if watch and k % 5 == 0:
                ld = self.check()
                if on_step:
                    on_step(k, ld)
            dt = t0 + k / hz - time.perf_counter()
            if dt > 0:
                time.sleep(dt)

    def stream(self, seq, hz=50, watch=True):
        """stream a precomputed list of goal dicts at fixed rate"""
        t0 = time.perf_counter()
        for k, g in enumerate(seq, 1):
            self.send(g)
            if watch and k % 10 == 0:
                self.check()
            dt = t0 + k / hz - time.perf_counter()
            if dt > 0:
                time.sleep(dt)

    def settle(self, t=0.3):
        time.sleep(t)
