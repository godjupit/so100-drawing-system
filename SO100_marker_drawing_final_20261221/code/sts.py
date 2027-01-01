"""Minimal Feetech STS3215 bus driver (SO-100 arm) over pyserial.

Protocol: 0xFF 0xFF ID LEN INSTR PARAMS... CHECKSUM, little-endian 16-bit values.
"""
import time
import serial

# control table addresses (STS3215)
ADDR_ID = 5
ADDR_MIN_LIMIT = 9
ADDR_MAX_LIMIT = 11
ADDR_P = 21
ADDR_D = 22
ADDR_I = 23
ADDR_OFFSET = 31
ADDR_MODE = 33
ADDR_TORQUE = 40
ADDR_ACC = 41
ADDR_GOAL_POS = 42
ADDR_GOAL_TIME = 44
ADDR_GOAL_SPEED = 46
ADDR_TORQUE_LIMIT = 48
ADDR_LOCK = 55
ADDR_PRESENT_POS = 56
ADDR_PRESENT_SPEED = 58
ADDR_PRESENT_LOAD = 60
ADDR_VOLTAGE = 62
ADDR_TEMP = 63
ADDR_MOVING = 66
ADDR_CURRENT = 69

INST_PING = 0x01
INST_READ = 0x02
INST_WRITE = 0x03
INST_SYNC_READ = 0x82
INST_SYNC_WRITE = 0x83


def _sm(v, bit=15):
    """sign-magnitude decode"""
    return -(v & ((1 << bit) - 1)) if v & (1 << bit) else v


class STSBus:
    def __init__(self, port="COM3", baud=1_000_000, timeout=0.02):
        self.ser = serial.Serial(port, baud, timeout=timeout)
        self.ser.reset_input_buffer()

    def close(self):
        self.ser.close()

    # ---------- low level ----------
    def _packet(self, sid, inst, params=b""):
        body = bytes([sid, len(params) + 2, inst]) + bytes(params)
        chk = (~sum(body)) & 0xFF
        return b"\xff\xff" + body + bytes([chk])

    def _read_status(self, sid, nparams):
        need = 6 + nparams
        data = b""
        t0 = time.time()
        while len(data) < need and time.time() - t0 < 0.05:
            data += self.ser.read(need - len(data))
        i = data.find(b"\xff\xff")
        if i < 0 or len(data) - i < need:
            return None
        pkt = data[i:i + need]
        if pkt[2] != sid:
            return None
        body = pkt[2:-1]
        if ((~sum(body)) & 0xFF) != pkt[-1]:
            return None
        return pkt[5:5 + nparams]

    def ping(self, sid):
        self.ser.reset_input_buffer()
        self.ser.write(self._packet(sid, INST_PING))
        return self._read_status(sid, 0) is not None

    def read(self, sid, addr, n, retries=3):
        for _ in range(retries):
            self.ser.reset_input_buffer()
            self.ser.write(self._packet(sid, INST_READ, [addr, n]))
            r = self._read_status(sid, n)
            if r is not None:
                return r
        raise IOError(f"read failed id={sid} addr={addr}")

    def read_u8(self, sid, addr):
        return self.read(sid, addr, 1)[0]

    def read_u16(self, sid, addr):
        r = self.read(sid, addr, 2)
        return r[0] | (r[1] << 8)

    def write(self, sid, addr, data, retries=3):
        for _ in range(retries):
            self.ser.reset_input_buffer()
            self.ser.write(self._packet(sid, INST_WRITE, [addr] + list(data)))
            if self._read_status(sid, 0) is not None:
                return
        raise IOError(f"write failed id={sid} addr={addr}")

    def write_u8(self, sid, addr, v):
        self.write(sid, addr, [v & 0xFF])

    def write_u16(self, sid, addr, v):
        self.write(sid, addr, [v & 0xFF, (v >> 8) & 0xFF])

    def sync_write(self, addr, n, id_data):
        """id_data: dict id -> list of n bytes"""
        params = [addr, n]
        for sid, d in id_data.items():
            params += [sid] + list(d)
        self.ser.write(self._packet(0xFE, INST_SYNC_WRITE, params))

    def sync_read(self, addr, n, ids):
        """SYNC READ (0x82): one request, each servo answers in turn. returns id->bytes"""
        self.ser.reset_input_buffer()
        self.ser.write(self._packet(0xFE, INST_SYNC_READ, [addr, n] + list(ids)))
        need = len(ids) * (6 + n)
        data = b""
        t0 = time.time()
        while len(data) < need and time.time() - t0 < 0.03:
            data += self.ser.read(need - len(data))
        out = {}
        i = 0
        while i + 6 + n <= len(data):
            if data[i] == 0xFF and data[i + 1] == 0xFF and data[i + 3] == n + 2:
                pkt = data[i:i + 6 + n]
                if ((~sum(pkt[2:-1])) & 0xFF) == pkt[-1]:
                    out[pkt[2]] = pkt[5:5 + n]
                    i += 6 + n
                    continue
            i += 1
        return out

    def positions_fast(self, ids):
        r = self.sync_read(ADDR_PRESENT_POS, 2, ids)
        if len(r) == len(ids):
            return {i: _sm(r[i][0] | (r[i][1] << 8)) for i in ids}
        return {i: self.pos(i) for i in ids}  # fallback

    # ---------- high level ----------
    def pos(self, sid):
        return self.read_u16(sid, ADDR_PRESENT_POS) & 0x0FFF if False else _sm(self.read_u16(sid, ADDR_PRESENT_POS))

    def positions(self, ids):
        return {i: self.pos(i) for i in ids}

    def torque(self, ids, on):
        for i in ids:
            self.write_u8(i, ADDR_TORQUE, 1 if on else 0)

    def set_goals(self, goals, speed=0, acc=0):
        """goals: dict id -> position (0..4095). speed 0 = max. Uses sync write of
        acc(41), goal pos(42-43), goal time(44-45), goal speed(46-47)."""
        d = {}
        for sid, p in goals.items():
            p = int(round(p))
            d[sid] = [acc & 0xFF, p & 0xFF, (p >> 8) & 0xFF, 0, 0, speed & 0xFF, (speed >> 8) & 0xFF]
        self.sync_write(ADDR_ACC, 7, d)

    def status(self, sid):
        return dict(
            pos=self.pos(sid),
            torque=self.read_u8(sid, ADDR_TORQUE),
            volt=self.read_u8(sid, ADDR_VOLTAGE) / 10,
            temp=self.read_u8(sid, ADDR_TEMP),
            load=_sm(self.read_u16(sid, ADDR_PRESENT_LOAD), 10),
            minlim=self.read_u16(sid, ADDR_MIN_LIMIT),
            maxlim=self.read_u16(sid, ADDR_MAX_LIMIT),
            offset=_sm(self.read_u16(sid, ADDR_OFFSET), 11),
            mode=self.read_u8(sid, ADDR_MODE),
            P=self.read_u8(sid, ADDR_P),
            torque_limit=self.read_u16(sid, ADDR_TORQUE_LIMIT),
        )
