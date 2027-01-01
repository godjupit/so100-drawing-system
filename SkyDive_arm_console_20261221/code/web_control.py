"""网页控制台：左边相机画面，右边按键 —— 让 SkyDive（或人）一步一步控制画笔机械臂。

启动（在 Robot 文件夹或 draw 文件夹里）：
  python go.py web              真机（COM3）。浏览器自动打开 http://127.0.0.1:8765
  python go.py web --sim        模拟：不连机械臂，用来试界面和接口
  python go.py web --idle 0     关掉"空闲 10 分钟自动回休息位"
  python go.py web --host 0.0.0.0   SkyDive 在另一台电脑上时才用（局域网里谁都能控制，注意）
在终端按 Ctrl+C 退出：会自动抬笔、回休息位、放松关节。

运动全部复用画图代码：Plotter 的编码器闭环 XY、慢速落笔/抬笔、收笔停顿、安全框（pen_cal.json 的
center ± box_half）、负载看门狗；休息位用 rest.go_rest。坐标和 drawing.py 一样：
  u = 右（站在机械臂后面看纸），v = 前（远离机械臂），单位 mm，原点 = 绘图中心。
笔抬起时移动 = 空走；笔落下时移动 = 画直线。

HTTP 接口（全部 JSON；SkyDive 可以不用网页直接调）：
  GET  /api/state                 当前状态（位置、笔、是否忙、温度、轨迹……）
  GET  /api                       这份说明
  POST /api/cmd  {"cmd": ...}     执行一条命令，做完才返回 {"ok":..., "msg"/"error":..., "state":...}
       start                      上电，抬笔移到绘图中心
       move    {"du": 5, "dv": 0} 相对移动 mm：du 右(+)/左(-)，dv 前(+，远离机械臂)/后(-)
       goto    {"u": 0, "v": 10}  移到纸面坐标 mm
       pen_down / pen_up          落笔 / 抬笔
       center                     抬笔回中心
       press   {"mm": 0.5}        落笔再深 0.5 mm（负 = 更轻），只在本次运行有效
       stop                       急停：立即返回，机械臂停在原地（任何时候都能发）
       rest                       抬笔、回休息位、放松关节 1-5
       clear_trail                清空小地图上的轨迹
     忙的时候再发命令会得到 {"ok": false, "error": "正在执行……"}（急停除外）。
     POST 必须带 Content-Type: application/json（挡住别的网页偷偷发命令）。
  GET  /api/snapshot.jpg          两个相机上下拼成一张图（最上面一行是机械臂状态），给 SkyDive 看
  GET  /api/cam/<n>.jpg           第 n 个相机（0 起）的一帧；/api/cam/<n>.mjpg 是实时视频流
  GET  /api/cameras               相机列表（名字、旋转、镜像）
  POST /api/view {"cam":0,"rot":90,"mirror":false}   设置画面旋转/镜像（存在 cam_view.json）
相机由服务端用 OpenCV 直接读（cams.py），跳过笔记本自带摄像头；网页左边上下显示全部外接相机。
"""
import argparse
import contextlib
import io
import json
import math
import os
import queue
import re
import threading
import time
import webbrowser
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlparse

import numpy as np
import serial

from arm import Arm, SafetyStop, ALL_IDS, ARM_IDS
from ik import load_cal, PenIK, LIMITS, TICK2RAD
from plotter import Plotter
from cams import CameraHub

HERE = os.path.dirname(os.path.abspath(__file__))
HTML_FILE = os.path.join(HERE, "web_control.html")
DEFAULT_PORT = 8765
MAX_TEMP = 55              # 和 go.py check 一样
DIP_MM = 1.5               # 和 go.py draw 默认一样：落笔后先多压 1.5 mm 再回来（左右方向的线才不淡）
REACH_ERR_MM = 0.5         # 和 draw_prompt.reach_ok 一样
REACH_MARGIN_X = 0.006     # 给 XY 闭环留的 +x 余量（m）
MAX_STEP_MM = 80           # move 一次最多走多远
PRESS_ADJ_MAX = 0.003      # press 本次运行最多调 ±3 mm
GOAL_IDS = (1, 2, 3, 4)


class UserStop(SafetyStop):
    """急停按钮"""


class BadRequest(Exception):
    """参数不对 / 现在不能做：机械臂没动过"""


# ----------------------------------------------------------------------------- 模拟机械臂
class _SimBus:
    def __init__(self, arm):
        self.arm = arm

    def pos(self, sid):
        return self.arm._pos[sid]

    def positions_fast(self, ids):
        return {i: self.arm._pos[i] for i in ids}


class SimArm(Arm):
    """不连串口的假机械臂：舵机位置 = 目标位置。只用来试界面和接口。"""

    def __init__(self, log=print):
        from rest import REST                      # module level = constants + functions only
        self.log = log
        self.load_limit = 750
        self.goal = {}
        self.enabled = False
        self._pos = dict(REST)
        self._pos[6] = load_cal().get("grip_goal", 2172)
        self.bus = _SimBus(self)

    def read_pos(self, ids=ALL_IDS):
        return {i: self._pos[i] for i in ids}

    def read_load(self, ids=ARM_IDS):
        return {i: 0 for i in ids}

    def read_temp(self, ids=ALL_IDS):
        return {i: 30 for i in ids}

    def enable(self, ids=ALL_IDS):
        for i in ids:
            self.goal[i] = self._pos[i] = int(np.clip(self._pos[i], *LIMITS[i]))
        self.enabled = True
        self.log("[模拟] torque ON")

    def set_torque_limit(self, sid, val):
        pass

    def set_gains(self, sid, P=None, I=None, D=None):
        pass

    def disable(self, ids=ALL_IDS):
        self.enabled = False
        self.log("[模拟] torque OFF")

    def close(self):
        pass

    def send(self, goals):
        for i, p in goals.items():
            self.goal[i] = self._pos[i] = int(round(np.clip(p, *LIMITS[i])))

    def send_with_speed(self, goals):
        self.send({i: p for i, (p, v) in goals.items()})

    def reset_speed(self, ids=(1, 2, 3, 4)):
        pass


# ----------------------------------------------------------------------------- 控制器
class Job:
    def __init__(self, cmd, args):
        self.cmd, self.args = cmd, args or {}
        self.done = threading.Event()
        self.result = None


class Controller:
    """所有串口操作都在一个工作线程里按顺序执行；一次只做一条命令。"""

    MOVING = ("move", "goto", "pen_down", "pen_up", "center", "press")

    def __init__(self, sim=False, idle_rest_s=600):
        from drawing import CENTER, XMIN, XMAX, YMIN, YMAX
        self.sim = sim
        self.idle_rest_s = idle_rest_s
        cal = load_cal()
        self.center = np.array(CENTER, float)
        self.xlim, self.ylim = (XMIN, XMAX), (YMIN, YMAX)
        r = math.radians(cal.get("rot_deg", 0.0))        # 和 go.py draw 一样：整幅图的旋转
        self.R = np.array([[math.cos(r), -math.sin(r)], [math.sin(r), math.cos(r)]])
        self.reach_ik = PenIK(cal)
        self.press_base = cal["press"]
        self.press_adj = 0.0
        self.pl = None
        self.powered = False
        self.tuned = False
        self.pen = "up"            # up / down / mid（急停在半空）
        self.uv = np.zeros(2)
        self.trail = []            # 落笔画过的线：[[ [u,v], ... ], ...]
        self.temps = {}
        self.msg = "未上电：点「上电」开始" + ("（模拟模式，不会动真机械臂）" if sim else "")
        self.error = None
        self.busy = None
        self.last_active = time.time()
        self.logs = deque(maxlen=60)
        self.cams = CameraHub()
        self.closing = False
        self.lock = threading.Lock()
        self.stop_ev = threading.Event()
        self.q = queue.Queue()
        threading.Thread(target=self._loop, daemon=True).start()

    # ---------------------------------------------------------------- 坐标
    def uv_to_xy(self, uv):
        w = self.R @ np.asarray(uv, float)
        return np.array([self.center[0] + w[1] / 1000.0, self.center[1] - w[0] / 1000.0])

    def xy_to_uv(self, xy):
        w = np.array([-(xy[1] - self.center[1]) * 1000.0, (xy[0] - self.center[0]) * 1000.0])
        return self.R.T @ w

    def _clamp(self, xy):
        c = np.array([np.clip(xy[0], *self.xlim), np.clip(xy[1], *self.ylim)])
        return c, bool(np.abs(c - xy).max() > 1e-7)

    def _z_levels(self, x, y):
        pl = self.pl
        zp = pl.z_paper(x, y)
        return zp - pl.press, zp + pl.lift

    def _reachable(self, xy):
        ik = self.reach_ik
        zd, zu = self._z_levels(*xy)
        seed = None if self.pl.ik.q_last is None else np.array(self.pl.ik.q_last)
        for dx in (0.0, REACH_MARGIN_X):
            for z in (zd, zu):
                ik.q_last = seed
                _, e = ik.ticks([xy[0] + dx, xy[1], z])
                if e > REACH_ERR_MM:
                    return False
        return True

    def _limit_reach(self, xy0, xy1):
        if self._reachable(xy1):
            return xy1, ""
        lo, hi = 0.0, 1.0
        for _ in range(7):
            mid = (lo + hi) / 2
            if self._reachable(xy0 + (xy1 - xy0) * mid):
                lo = mid
            else:
                hi = mid
        return xy0 + (xy1 - xy0) * lo, "（再远就够不到了，停在能到的最远处）"

    def _classify(self, pos):
        zd, zu = self._z_levels(*pos[:2])
        if pos[2] <= zd + 0.0015:
            return "down"
        if pos[2] >= zu - 0.0015:
            return "up"
        return "mid"

    # ---------------------------------------------------------------- 日志 / 状态
    def _log(self, s):
        line = f"{time.strftime('%H:%M:%S')} {s}"
        print(line, flush=True)
        self.logs.append(line)

    def _uvl(self):
        return [round(float(self.uv[0]), 1), round(float(self.uv[1]), 1)]

    def state(self):
        pl = self.pl
        pos = None if pl is None or pl.pos is None else pl.pos
        corners = [(self.xlim[0], self.ylim[0]), (self.xlim[0], self.ylim[1]),
                   (self.xlim[1], self.ylim[1]), (self.xlim[1], self.ylim[0])]
        box = [[round(float(v), 1) for v in self.xy_to_uv(c)] for c in corners]
        press = self.press_base + self.press_adj
        return {
            "sim": self.sim,
            "powered": self.powered,
            "busy": self.busy,
            "pen": self.pen,
            "u": self._uvl()[0], "v": self._uvl()[1],
            "xyz_mm": None if pos is None else [round(float(c) * 1000, 1) for c in pos],
            "box": box,
            "press_mm": round(press * 1000, 2),
            "press_adj_mm": round(self.press_adj * 1000, 2),
            "temps": self.temps,
            "max_temp": MAX_TEMP,
            "msg": self.msg,
            "error": self.error,
            "trail": self.trail,
            "logs": list(self.logs)[-14:],
            "idle_s": round(time.time() - self.last_active),
            "auto_rest_s": self.idle_rest_s if self.powered else 0,
            "cameras": self.cams.info(),
        }

    # ---------------------------------------------------------------- 提交命令（HTTP 线程）
    def submit(self, cmd, args=None, wait=True, timeout=180):
        args = args or {}
        if cmd == "stop":
            self.stop_ev.set()
            self._log("■ 急停")
            return {"ok": True, "msg": "急停已发出" if self.busy else "已停（本来就没在动）", "state": self.state()}
        if cmd == "clear_trail":
            self.trail = []
            return {"ok": True, "msg": "轨迹已清空", "state": self.state()}
        if cmd not in ("start", "rest") + self.MOVING:
            return {"ok": False, "error": f"不认识的命令 {cmd!r}", "state": self.state()}
        with self.lock:
            if self.closing:
                return {"ok": False, "error": "控制台正在退出", "state": self.state()}
            if self.busy:
                return {"ok": False, "error": f"正在执行「{self.busy}」，等它做完（或按急停）", "state": self.state()}
            self.busy = cmd
            self.stop_ev.clear()
        job = Job(cmd, args)
        self.q.put(job)
        if not wait:
            return {"ok": True, "msg": "已开始", "state": self.state()}
        if not job.done.wait(timeout):
            return {"ok": False, "error": "超时：命令还在执行", "state": self.state()}
        return job.result

    # ---------------------------------------------------------------- 工作线程
    def _loop(self):
        last_temp = 0.0
        while True:
            try:
                job = self.q.get(timeout=0.5)
            except queue.Empty:
                job = None
            if job is None:
                now = time.time()
                if not (self.powered and self.pl) or self.busy:
                    continue
                if now - last_temp > 5:
                    last_temp = now
                    try:
                        self.temps = {int(k): int(v) for k, v in self.pl.arm.read_temp().items()}
                    except serial.SerialException as e:
                        self._disconnected(e)
                        continue
                    except Exception as e:
                        self._log(f"读温度失败：{e!r}")
                if self.idle_rest_s and now - self.last_active > self.idle_rest_s:
                    with self.lock:
                        if self.busy or self.closing:
                            continue
                        self.busy = "rest"
                        self.stop_ev.clear()
                    job = Job("rest", {"auto": True})
                else:
                    continue
            self._exec(job)

    def _exec(self, job):
        self.error = None
        self._log(f"▶ {job.cmd} {json.dumps(job.args, ensure_ascii=False) if job.args else ''}")
        res = {"ok": True}
        try:
            self._run(job.cmd, job.args)
            res["msg"] = self.msg
        except BadRequest as e:
            self.error = str(e)
            res = {"ok": False, "error": self.error}
        except UserStop:
            self._hold(relieve=False)
            self.msg = f"已急停：停在 u={self._uvl()[0]} v={self._uvl()[1]} mm，笔{_PEN_ZH[self.pen]}"
            res = {"ok": False, "error": self.msg}
        except SafetyStop as e:            # 负载看门狗
            self._hold(relieve=True)
            self.error = f"负载过高，已急停并松劲：{e}。检查笔有没有卡住，再点「抬笔」"
            res = {"ok": False, "error": self.error}
        except serial.SerialException as e:   # USB 转串口断了：旧句柄废了，不能再用
            self._disconnected(e)
            res = {"ok": False, "error": self.error}
        except Exception as e:
            if self.pl is not None and self.pl.pos is not None:
                self._hold(relieve=False)
            self.error = str(e) or repr(e)
            res = {"ok": False, "error": self.error}
        finally:
            self.last_active = time.time()
            with self.lock:
                self.busy = None
            self._log(("✔ " + self.msg) if res["ok"] else ("✘ " + res["error"]))
            res["state"] = self.state()
            job.result = res
            job.done.set()

    def _disconnected(self, e):
        """串口断开（USB 线松了/拔了）：关掉旧句柄、标成未上电。插回 USB 后点「上电」重新连接。"""
        try:
            self.pl.close()
        except Exception:
            pass
        self.pl = None
        self.powered = False
        self.tuned = False
        self.pen = "mid"
        self.error = ("串口断开（COM3 没了）：检查机械臂的 USB 线。舵机如果还有 12 V 电，会停在原地继续出力；"
                      "插回 USB 后点「上电」重新连接，再点「休息」。要马上放松就扶住机械臂再断 12 V 电源。")
        self.msg = "串口断开"
        self._log(f"✘ 串口断开：{e!r}")

    def _chk(self):
        if self.stop_ev.is_set():
            raise UserStop("急停")

    def _tune(self):
        """和 draw_paths_mm 一样：腕关节力矩上限（笔顶到东西时软一点）、底座出厂增益"""
        from drawing import PAN_GAINS
        from probe2 import WRIST_TL                   # module level = constants + functions only
        self.pl.arm.set_torque_limit(4, WRIST_TL)
        self.pl.arm.set_gains(1, **PAN_GAINS)
        self.tuned = True

    def _hook(self, arm):
        orig = arm.check

        def check(ids=(2, 3, 4)):
            if self.stop_ev.is_set():
                raise UserStop("急停")
            return orig(ids)
        arm.check = check            # Arm.move / stream 和 Plotter 闭环每 0.1-0.5 s 调一次

    def _hold(self, relieve):
        """停在原地。relieve=False：不再发新目标，舵机停在最后一个目标上；True：目标 = 当前位置（松劲）。
        之后的位置：XY 用编码器（闭环让实际 XY ≈ 目标），Z 用命令值（画图一直在命令空间里算高度）。"""
        pl = self.pl
        was_down = self.pen == "down"
        try:
            arm = pl.arm
            act = arm.bus.positions_fast([1, 2, 3, 4, 5])
            if relieve:
                arm.send({i: act[i] for i in (1, 2, 3, 4, 5)})
            qa = np.array([act[i] for i in GOAL_IDS]) * TICK2RAD
            qg = np.array([arm.goal.get(i, act[i]) for i in GOAL_IDS]) * TICK2RAD
            pa = pl.ik.fk(qa)[0]
            pg = pl.ik.fk(qg)[0]
            pos = np.array([pa[0], pa[1], pa[2] if relieve else pg[2]])
            pl.pos = pos
            pl.ik.q_last = qa if relieve else qg
            self.uv = self.xy_to_uv(pos[:2])
            self.pen = self._classify(pos)
        except Exception as e:
            self._log(f"读位置失败：{e!r}")
            self.pen = "mid"
        if was_down and self.trail:
            self.trail[-1].append(self._uvl())

    # ---------------------------------------------------------------- 命令
    def _run(self, cmd, a):
        if cmd == "start":
            return self._start()
        if cmd == "rest":
            return self._rest(auto=a.get("auto", False))
        if not self.powered or self.pl is None:
            raise BadRequest("还没上电：先点「上电」")
        hot = {i: t for i, t in self.temps.items() if t > MAX_TEMP}
        if hot and cmd not in ("pen_up",):
            raise BadRequest(f"舵机过热 {hot}：先点「休息」放松几分钟")
        if not self.tuned:
            self._tune()
        if cmd == "move":
            du, dv = _num(a, "du"), _num(a, "dv")
            if math.hypot(du, dv) > MAX_STEP_MM:
                raise BadRequest(f"一次最多走 {MAX_STEP_MM} mm")
            return self._move_uv(self.uv + [du, dv])
        if cmd == "goto":
            return self._move_uv([_num(a, "u"), _num(a, "v")])
        if cmd == "pen_down":
            return self._pen_down()
        if cmd == "pen_up":
            self._pen_up()
            self.msg = f"笔已抬起（u={self._uvl()[0]} v={self._uvl()[1]} mm）"
            return
        if cmd == "center":
            if self.pen != "up":
                self._pen_up()
            self._move_uv([0.0, 0.0])
            self.msg = "笔抬起，已回到绘图中心"
            return
        if cmd == "press":
            return self._press(_num(a, "mm"))

    def _start(self):
        if self.powered and self.pl is not None:
            if self.pen != "up":
                self._pen_up()
            self._move_uv([0.0, 0.0])
            self.msg = "已经上电：笔抬起，回到绘图中心"
            return
        cal = load_cal()
        if cal.get("needs_ladder"):
            raise BadRequest("刚示教过、纸面高度还没定：先 python go.py ladder，再 python go.py setz")
        if self.pl is not None:            # 上次上电中途失败：先关掉旧串口
            try:
                self.pl.close()
            except Exception:
                pass
            self.pl = None
        if self.sim:
            arm = SimArm(log=self._log)
        else:
            import go                                   # module level = functions only
            buf = io.StringIO()
            with contextlib.redirect_stdout(buf):
                ok = go.check(verbose=False)
            out = buf.getvalue().strip()
            if out:
                self._log(out)
            if not ok:
                raise RuntimeError("自检没通过：" + (out or "看终端输出"))
            try:
                arm = Arm(port=go.PORT, log=self._log)
            except Exception as e:
                raise RuntimeError(f"打不开串口：{e}（是不是另一个终端还开着 go.py？）")
        self._hook(arm)
        try:
            pl = Plotter(arm=arm, cal=cal)
            pl.closed_loop = True          # 和 draw_paths_mm 一样：编码器 + FK 外环
            pl.I = None
            pl.down_dip = DIP_MM / 1000.0
            self.press_base = pl.press
            pl.press = self.press_base + self.press_adj
            self.pl = pl
            orig_ap = pl.actual_pen

            def actual_pen():          # Plotter 闭环每个周期（20 ms）都读一次 -> 急停 20 ms 内生效
                if self.stop_ev.is_set():
                    raise UserStop("急停")
                return orig_ap()
            pl.actual_pen = actual_pen
            pl.start()                    # 扭矩上（先把目标设成当前位置）、夹爪到 grip_goal、不在画图姿态就先到悬停
        except BaseException:
            if not arm.enabled:            # 还没上扭矩：关掉串口；上了扭矩就留着 pl，让「休息」能把它放回去
                arm.close()
                self.pl = None
            raise
        self.powered = True
        self._tune()
        self.pen = "mid"
        self.uv = self.xy_to_uv(pl.pos[:2])
        self._chk()
        pl.travel(*self.center)        # 先抬到抬笔高度，再移到中心
        self.uv = np.zeros(2)
        self.pen = "up"
        try:
            self.temps = {int(k): int(v) for k, v in arm.read_temp().items()}
        except Exception:
            pass
        self.msg = "已上电：笔抬起，在绘图中心"

    def _rest(self, auto=False):
        pl = self.pl
        if pl is None:
            self.msg = "已经在休息（关节放松）"
            return
        from rest import go_rest                          # module level = constants + functions only
        if pl.pos is not None and pl.arm.enabled:
            if self.powered and self.pen != "up":
                self._pen_up()
            self.tuned = False         # go_rest 会恢复增益/力矩上限；中途急停的话下次移动前重新设
            go_rest(pl)                # 抬笔、恢复增益/力矩上限、回折叠位、放松关节 1-5（夹爪继续夹笔）
        else:
            pl.arm.disable([1, 2, 3, 4, 5])
        pl.close()
        self.pl = None
        self.powered = False
        self.pen = "up"
        self.msg = (f"空闲 {self.idle_rest_s // 60} 分钟，" if auto else "") + "已回休息位，关节 1-5 放松（夹爪仍夹着笔）"

    def _pen_up(self):
        pl = self.pl
        p = np.array(pl.pos, float)
        if self.pen == "down":
            # 和 Plotter.stroke 收笔一样：笔压在终点上停一下让闭环追上，再慢慢抬起最初几毫米
            if pl.end_dwell > 0:
                pl._run_closed([p] * int(pl.end_dwell * pl.hz), force_int=True, kp=pl.lift_kp, ki=pl.lift_ki)
            self._chk()
            pl._lift_closed(p, p[2] + pl.slow_zone, pl.slow_speed)
            self._chk()
        zu = pl.z_paper(*p[:2]) + pl.lift
        if abs(pl.pos[2] - zu) > 1e-4:
            pl.line_to([p[0], p[1], zu], 0.03)
        self.pen = "up"

    def _pen_down(self):
        pl = self.pl
        if self.pen == "down":
            self.msg = "笔已经是落下的"
            return
        x, y = pl.pos[:2]
        z0 = pl.z_paper(x, y) - pl.press
        # 和 Plotter.stroke 落笔一样：最后 4 mm 慢速，再多压 down_dip 回来
        if pl.pos[2] > z0 + pl.slow_zone + 1e-4:
            pl.line_to([x, y, z0 + pl.slow_zone], 0.015)
        self._chk()
        pl.line_to([x, y, z0], pl.slow_speed)
        if pl.down_dip > 0:
            pl.line_to([x, y, z0 - pl.down_dip], pl.slow_speed)
            pl.line_to([x, y, z0], pl.slow_speed)
        self.pen = "down"
        self.trail.append([self._uvl()])
        self.msg = f"笔已落下（u={self._uvl()[0]} v={self._uvl()[1]} mm）：现在移动就会画线"

    def _move_uv(self, uv_target):
        pl = self.pl
        xy0 = np.array(pl.pos[:2], float)
        xy1, clamped = self._clamp(self.uv_to_xy(uv_target))
        xy1, note = self._limit_reach(xy0, xy1)
        if np.linalg.norm(xy1 - xy0) < 2e-4:
            if self.pen == "mid":
                self._pen_up()
            self.msg = ("已到安全边界，这个方向不能再走" if clamped else "这个方向够不到了") if (clamped or note) else "没有移动"
            return
        if self.pen == "mid":
            self._pen_up()
        drawing = self.pen == "down"
        if drawing:
            d = np.linalg.norm(xy1 - xy0)
            n = max(1, int(np.ceil(d / 0.001)))
            pts = [xy0 + (xy1 - xy0) * s for s in np.linspace(0, 1, n + 1)[1:]]
            pl.path([[x, y, pl.z_paper(x, y) - pl.press] for x, y in pts], pl.draw_speed)
        else:
            pl.line_to(pl.up_at(*xy1), pl.travel_speed)
        self.uv = self.xy_to_uv(xy1)
        if drawing:
            if not self.trail:
                self.trail.append([])
            self.trail[-1].append(self._uvl())
        u, v = self._uvl()
        self.msg = f"{'画线' if drawing else '移动'}到 u={u} v={v} mm" + ("（已到安全边界）" if clamped else "") + note

    def _press(self, mm):
        adj = float(np.clip(self.press_adj + mm / 1000.0, -PRESS_ADJ_MAX, PRESS_ADJ_MAX))
        self.press_adj = round(adj, 5)
        pl = self.pl
        pl.press = self.press_base + self.press_adj
        if self.pen == "down":
            x, y = pl.pos[:2]
            pl.line_to([x, y, pl.z_paper(x, y) - pl.press], pl.slow_speed)
        self.msg = (f"落笔深度 {pl.press * 1000:.1f} mm（本次 {self.press_adj * 1000:+.1f} mm，只在这次运行有效；"
                    f"要保存：python go.py press {self.press_adj * 1000:+.1f}）")

    # ---------------------------------------------------------------- 退出
    def shutdown(self):
        with self.lock:
            self.closing = True
        if self.busy:
            self.stop_ev.set()
            t0 = time.time()
            while self.busy and time.time() - t0 < 10:
                time.sleep(0.05)
        if self.pl is not None:
            self._log("退出前抬笔、回休息位……")
            with self.lock:
                self.busy = "rest"
                self.stop_ev.clear()
            job = Job("rest", {})
            self.q.put(job)
            if not job.done.wait(90) or not job.result["ok"]:
                print("[X] 回休息位失败：手扶机械臂，再运行 python go.py rest；不行就断开舵机电源。")


_PEN_ZH = {"up": "抬起", "down": "落下", "mid": "在半空"}


def _num(a, k):
    try:
        v = float(a.get(k, 0.0))
    except (TypeError, ValueError):
        raise BadRequest(f"{k} 要是数字")
    if not math.isfinite(v):
        raise BadRequest(f"{k} 要是数字")
    return v


# ----------------------------------------------------------------------------- HTTP
def make_handler(ctl):
    class H(BaseHTTPRequestHandler):
        server_version = "RobotWeb/1.0"

        def log_message(self, fmt, *args):      # 终端只打印命令，不打印每次轮询
            pass

        def _send(self, code, body, ctype="application/json; charset=utf-8"):
            if isinstance(body, (dict, list)):
                body = json.dumps(body, ensure_ascii=False).encode("utf-8")
            elif isinstance(body, str):
                body = body.encode("utf-8")
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def _origin_ok(self):
            o = self.headers.get("Origin")
            return not o or urlparse(o).netloc == self.headers.get("Host", "")

        def do_GET(self):
            path = urlparse(self.path).path
            if path in ("/", "/index.html"):
                with open(HTML_FILE, "rb") as f:
                    return self._send(200, f.read(), "text/html; charset=utf-8")
            if path == "/api/state":
                return self._send(200, ctl.state())
            if path == "/api":
                return self._send(200, __doc__, "text/plain; charset=utf-8")
            if path == "/api/cameras":
                return self._send(200, {"cameras": ctl.cams.info()})
            if path == "/api/snapshot.jpg":
                st = ctl.state()
                line = (f"{'POWERED' if st['powered'] else 'OFF'}  pen {st['pen'].upper()}  "
                        f"u {st['u']:+.1f}  v {st['v']:+.1f} mm  {time.strftime('%H:%M:%S')}")
                jpg = ctl.cams.combined(line)
                if jpg is None:
                    return self._send(404, {"ok": False, "error": "没有找到外接相机"})
                return self._send(200, jpg, "image/jpeg")
            m = re.fullmatch(r"/api/cam/(\d+)\.(jpg|mjpg)", path)
            if m:
                cam = ctl.cams.get(int(m.group(1)))
                if cam is None:
                    return self._send(404, {"ok": False, "error": "没有这个相机"})
                if m.group(2) == "jpg":
                    jpg, _ = cam.latest()
                    if jpg is None:
                        return self._send(503, {"ok": False, "error": cam.error or "相机还没出画面"})
                    return self._send(200, jpg, "image/jpeg")
                return self._mjpeg(cam)
            return self._send(404, {"ok": False, "error": "not found"})

        def _mjpeg(self, cam):
            seq, jpg = cam.next_frame(-1, 6.0)
            if jpg is None:
                return self._send(503, {"ok": False, "error": cam.error or "相机还没出画面"})
            self.send_response(200)
            self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            try:
                while not ctl.closing:
                    self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: %d\r\n\r\n" % len(jpg)
                                     + jpg + b"\r\n")
                    self.wfile.flush()
                    s2, j2 = cam.next_frame(seq, 3.0)
                    if s2 == seq and not cam.running:
                        break
                    if j2 is not None:
                        seq, jpg = s2, j2
            except OSError:            # 网页关了 / 刷新了
                pass

        def do_POST(self):
            path = urlparse(self.path).path
            if not self._origin_ok():
                return self._send(403, {"ok": False, "error": "拒绝：来自别的网页"})
            n = int(self.headers.get("Content-Length") or 0)
            if n > 4_000_000:
                return self._send(413, {"ok": False, "error": "太大"})
            body = self.rfile.read(n) if n else b""
            ctype = (self.headers.get("Content-Type") or "").split(";")[0].strip().lower()
            if path in ("/api/cmd", "/api/view") and ctype != "application/json":
                return self._send(415, {"ok": False, "error": "要 Content-Type: application/json"})
            if path == "/api/view":
                try:
                    req = json.loads(body.decode("utf-8") or "{}")
                    info = ctl.cams.set_view(int(req["cam"]), req.get("rot"), req.get("mirror"), req.get("label"))
                except Exception:
                    return self._send(400, {"ok": False, "error": '格式：{"cam": 0, "rot": 90, "mirror": false}'})
                return self._send(200, {"ok": True, "camera": info})
            if path == "/api/cmd":
                if ctype != "application/json":
                    return self._send(415, {"ok": False, "error": "要 Content-Type: application/json"})
                try:
                    req = json.loads(body.decode("utf-8") or "{}")
                    cmd = str(req.pop("cmd"))
                except Exception:
                    return self._send(400, {"ok": False, "error": '格式：{"cmd": "move", "du": 5, "dv": 0}'})
                return self._send(200, ctl.submit(cmd, req))
            return self._send(404, {"ok": False, "error": "not found"})

    return H


def serve(sim=False, host="127.0.0.1", port=DEFAULT_PORT, idle_min=10.0, open_browser=True):
    ctl = Controller(sim=sim, idle_rest_s=int(idle_min * 60))
    srv = ThreadingHTTPServer((host, port), make_handler(ctl))
    srv.daemon_threads = True
    url = f"http://{'127.0.0.1' if host in ('0.0.0.0', '') else host}:{port}/"
    print(f"机械臂控制台（{'模拟，不连机械臂' if sim else '真机 COM3'}）：{url}")
    print("  网页上点「上电」才会动机械臂；终端 Ctrl+C 退出（会自动抬笔回休息位）")
    if host in ("0.0.0.0", ""):
        print("  [!] 监听所有网卡：同一局域网里的人都能控制机械臂")
    if open_browser:
        try:
            webbrowser.open(url)
        except Exception:
            pass
    try:
        srv.serve_forever(poll_interval=0.3)
    except KeyboardInterrupt:
        print("\n正在退出……")
    finally:
        srv.server_close()
        ctl.shutdown()
        print("已退出")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--sim", action="store_true", help="模拟模式：不连机械臂")
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=DEFAULT_PORT)
    ap.add_argument("--idle", type=float, default=10.0, help="空闲多少分钟自动回休息位（0 = 不自动）")
    ap.add_argument("--no-open", action="store_true", help="不自动打开浏览器")
    a = ap.parse_args()
    serve(a.sim, a.host, a.port, a.idle, not a.no_open)


if __name__ == "__main__":
    main()
