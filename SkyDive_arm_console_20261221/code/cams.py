"""服务端读 USB 相机（OpenCV + DirectShow），给网页控制台和 SkyDive 用。

- 用 ffmpeg 按名字列出相机（DirectShow 顺序 = cv2.CAP_DSHOW 的编号），跳过笔记本自带摄像头（对着人）。
- 每个相机一个读帧线程，有人看（网页视频流 / 快照）才打开，20 s 没人要就关掉。
- 旋转/镜像在这里做，网页、视频流、快照看到的是同一个方向；设置存在 cam_view.json。
"""
import json
import os
import re
import shutil
import subprocess
import threading
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
VIEW_FILE = os.path.join(HERE, "cam_view.json")
BUILTIN_RE = re.compile(r"integrated|built-?in|facetime|内置|集成", re.I)
FPS = 12
WARMUP_FRAMES = 12          # 刚打开的前几帧是黑的（自动曝光还没稳定）
OPEN_LOCK = threading.Lock()   # DirectShow 两个相机同时打开会失败：一个一个开
IDLE_CLOSE_S = 20
# 12-21 实拍：USB2.0_CAM1 装在夹爪上（能看到笔），H65 在桌边拍整个桌面
DEFAULT_LABELS = {"USB2.0_CAM1": "夹爪相机", "H65 USB CAMERA": "桌面相机"}


def list_dshow_video():
    """[(dshow 编号, 名字)]，包括自带摄像头"""
    exe = shutil.which("ffmpeg")
    if not exe:
        return []
    try:
        r = subprocess.run([exe, "-hide_banner", "-list_devices", "true", "-f", "dshow", "-i", "dummy"],
                           capture_output=True, text=True, encoding="utf-8", errors="replace", timeout=10)
    except Exception:
        return []
    return list(enumerate(re.findall(r'"([^"]+)"\s*\(video\)', r.stderr)))


def _load_views():
    try:
        with open(VIEW_FILE, encoding="utf-8") as f:
            return json.load(f)
    except Exception:
        return {}


class Camera:
    def __init__(self, cid, dev, name, view):
        self.id, self.dev, self.name = cid, dev, name
        self.view = view                      # {"label", "rot", "mirror"}
        self.cond = threading.Condition()
        self.lock = threading.Lock()
        self.jpeg, self.raw, self.seq, self.t = None, None, 0, 0.0
        self.last_req = 0.0
        self.running = False
        self.error = None

    @property
    def label(self):
        return self.view.get("label") or DEFAULT_LABELS.get(self.name) or f"相机 {self.id + 1}"

    def info(self):
        return {"id": self.id, "name": self.name, "label": self.label, "rot": self.view.get("rot", 0),
                "mirror": bool(self.view.get("mirror")), "running": self.running, "error": self.error,
                "frame_age_s": round(time.time() - self.t, 1) if self.jpeg else None}

    def touch(self):
        self.last_req = time.time()
        with self.lock:
            if self.running:
                return
            self.running = True
        threading.Thread(target=self._run, daemon=True, name=f"cam{self.id}").start()

    def _orient(self, f):
        import cv2
        r = int(self.view.get("rot", 0)) % 360
        if r == 90:
            f = cv2.rotate(f, cv2.ROTATE_90_CLOCKWISE)
        elif r == 180:
            f = cv2.rotate(f, cv2.ROTATE_180)
        elif r == 270:
            f = cv2.rotate(f, cv2.ROTATE_90_COUNTERCLOCKWISE)
        if self.view.get("mirror"):
            f = cv2.flip(f, 1)
        return f

    def _run(self):
        import cv2
        cap = None
        try:
            with OPEN_LOCK:
                for attempt in range(3):
                    cap = cv2.VideoCapture(self.dev, cv2.CAP_DSHOW)
                    if cap.isOpened():
                        break
                    cap.release()
                    time.sleep(1.0)
                else:
                    self.error = "打不开（被别的程序占用？）"
                    return
                cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))   # 两个相机同时开，省 USB 带宽
                cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1280)
                cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 720)
                for _ in range(WARMUP_FRAMES):
                    cap.read()
            self.error = None
            fails, last = 0, 0.0
            while time.time() - self.last_req < IDLE_CLOSE_S:
                ok, f = cap.read()
                if not ok or f is None:
                    fails += 1
                    if fails > 50:
                        self.error = "读不到画面（线松了？）"
                        break
                    time.sleep(0.02)
                    continue
                fails = 0
                now = time.time()
                if now - last < 1.0 / FPS:
                    continue
                last = now
                f = self._orient(f)
                ok, buf = cv2.imencode(".jpg", f, [cv2.IMWRITE_JPEG_QUALITY, 75])
                if ok:
                    with self.cond:
                        self.jpeg, self.raw, self.t = buf.tobytes(), f, now
                        self.seq += 1
                        self.cond.notify_all()
        except Exception as e:
            self.error = repr(e)
        finally:
            if cap is not None:
                cap.release()
            with self.lock:
                self.running = False
            with self.cond:
                self.cond.notify_all()

    def next_frame(self, last_seq, timeout=3.0):
        """等一帧比 last_seq 新的画面 -> (seq, jpeg)；相机停了/超时返回旧的（可能是 None）"""
        self.touch()
        with self.cond:
            self.cond.wait_for(lambda: (self.seq != last_seq and self.jpeg is not None) or not self.running, timeout)
            return self.seq, self.jpeg

    def latest(self, timeout=5.0):
        """快照：1 s 内的帧直接用，否则等新的一帧 -> (jpeg, BGR 图)"""
        self.touch()
        if self.jpeg is None or time.time() - self.t > 1.0:
            self.next_frame(self.seq, timeout)
        return self.jpeg, self.raw


class CameraHub:
    def __init__(self):
        views = _load_views()
        self.cams = []
        for dev, name in list_dshow_video():
            if BUILTIN_RE.search(name):
                continue
            self.cams.append(Camera(len(self.cams), dev, name, views.get(name, {})))

    def get(self, cid):
        if 0 <= cid < len(self.cams):
            return self.cams[cid]
        return None

    def info(self):
        return [c.info() for c in self.cams]

    def set_view(self, cid, rot=None, mirror=None, label=None):
        c = self.get(cid)
        if c is None:
            raise KeyError(cid)
        if rot is not None:
            c.view["rot"] = int(rot) % 360 // 90 * 90
        if mirror is not None:
            c.view["mirror"] = bool(mirror)
        if label is not None:
            c.view["label"] = str(label)[:30]
        views = _load_views()
        for cam in self.cams:
            views[cam.name] = cam.view
        with open(VIEW_FILE, "w", encoding="utf-8") as f:
            json.dump(views, f, ensure_ascii=False, indent=2)
        return c.info()

    def combined(self, status_line="", width=960):
        """所有相机上下拼成一张 JPEG，每张上面一行英文标签（cv2 写不了中文），最上面一行机械臂状态"""
        import cv2
        tiles = []
        for c in self.cams:          # 先全部开起来（OPEN_LOCK 让它们排队），再逐个取帧
            c.touch()
        for c in self.cams:
            _, img = c.latest()
            if img is None:
                img = np.zeros((width * 9 // 16, width, 3), np.uint8)
                cv2.putText(img, "no image", (30, 80), cv2.FONT_HERSHEY_SIMPLEX, 1.5, (0, 0, 255), 3)
            else:
                img = cv2.resize(img, (width, int(img.shape[0] * width / img.shape[1])))
            bar = np.full((34, width, 3), 32, np.uint8)
            cv2.putText(bar, f"CAM {c.id + 1}: {c.name}", (10, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)
            tiles += [bar, img]
        if not tiles:
            return None
        if status_line:
            top = np.full((40, width, 3), 0, np.uint8)
            cv2.putText(top, status_line, (10, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (80, 220, 255), 2)
            tiles.insert(0, top)
        ok, buf = cv2.imencode(".jpg", np.vstack(tiles), [cv2.IMWRITE_JPEG_QUALITY, 80])
        return buf.tobytes() if ok else None
