"""I1 视频流接口：单路解码，多消费者。

视觉和面板订阅同一个实例。开两路会把带宽和 CPU 都翻倍，
所以这里只有一条解码线程，向外提供「最新帧」和「回调」。

两种源，契约相同，可以直接替换：

* ``RtspSource`` —— 旧网络摄像头 / 网络流（已退役方案，留作回退）；
* ``UvcSource`` —— PC 自带摄像头、USB 深度相机的 RGB（现阶段主用）。

断线不抛异常：read() 返回 None，内部按 reconnect_s 自动重连。
调用方只需要处理 None，不要自己 try/except 重连。
"""
from __future__ import annotations

import threading
import time
from dataclasses import dataclass
from typing import TYPE_CHECKING, Callable, Protocol

if TYPE_CHECKING:            # 只在类型检查时引入：没装 numpy/opencv 也能 import 本模块，
    import numpy as np       # 离线跑上下文或面板时不必为了一个注解装视觉依赖


@dataclass
class Frame:
    image: "np.ndarray"    # BGR
    ts: float              # time.monotonic()
    index: int


class VideoSource(Protocol):
    def open(self) -> None: ...
    def read(self, timeout: float = 0.0) -> Frame | None: ...
    def close(self) -> None: ...
    @property
    def meta(self) -> dict: ...


class _FrameSource:
    """只保存最新帧，所有视频来源共用读取和订阅逻辑。"""
    def __init__(self, url: str):
        self._thread: threading.Thread | None = None
        self._stop = threading.Event()
        self._lock = threading.Lock()
        self._frame: Frame | None = None
        self._seq = 0
        self._subs: list[Callable[[Frame], None]] = []
        self._meta = {"url": url, "width": 0, "height": 0, "fps": 0.0}

    def _publish(self, img, now: float) -> None:
        self._seq += 1
        frame = Frame(image=img, ts=now, index=self._seq)
        with self._lock:
            self._frame = frame
        for callback in self._subs:
            try:
                callback(frame)
            except Exception:
                pass

    def read(self, timeout: float = 0.0) -> Frame | None:
        deadline = time.monotonic() + timeout
        while True:
            with self._lock:
                if self._frame is not None:
                    return self._frame
            if time.monotonic() >= deadline:
                return None
            time.sleep(0.01)

    def subscribe(self, cb: Callable[[Frame], None]) -> None:
        self._subs.append(cb)

    @property
    def meta(self) -> dict:
        return dict(self._meta)


class _CaptureSource(_FrameSource):
    def __init__(self, url: str):
        super().__init__(url)
        self._cap = None

    def _release(self) -> None:
        if self._cap is not None:
            try:
                self._cap.release()
            except Exception:
                pass
            self._cap = None


class RtspSource(_CaptureSource):
    """OpenCV 拉 RTSP，后台线程解码，只保留最新一帧。

    不做帧队列：视觉要的是「现在」，积压的旧帧只会让联动变慢。
    """

    def __init__(self, url: str, transport: str = "tcp",
                 reconnect_s: float = 2.0, width: int = 0, height: int = 0):
        self.url = url
        self.transport = transport
        self.reconnect_s = reconnect_s
        # 本地视频文件（面板联调 / 无摄像头演示）不会自己按时间出帧，
        # OpenCV 会以几百 fps 把文件读完并占满 GIL，面板线程被饿到 ~1fps。
        # 只对非网络 URL 按源帧率节流；RTSP 的 read 本身就是实时的，不要动。
        low = (url or "").lower()
        self._is_file = bool(low) and not low.startswith(
            ("rtsp://", "http://", "https://", "udp://", "rtmp://"))
        self._frame_interval = 0.0
        self._want = (width, height)
        super().__init__(url)

    # ---------------- 生命周期 ----------------
    def open(self) -> None:
        import os
        os.environ.setdefault("OPENCV_FFMPEG_CAPTURE_OPTIONS",
                              f"rtsp_transport;{self.transport}")
        self._stop.clear()
        self._thread = threading.Thread(target=self._loop, name="rtsp", daemon=True)
        self._thread.start()

    def close(self) -> None:
        self._stop.set()
        if self._thread:
            self._thread.join(timeout=3.0)
        self._release()

    # ---------------- 内部 ----------------
    def _loop(self) -> None:
        import cv2
        while not self._stop.is_set():
            if self._cap is None:
                self._cap = cv2.VideoCapture(self.url, cv2.CAP_FFMPEG)
                if not self._cap.isOpened():
                    self._release()
                    self._stop.wait(self.reconnect_s)
                    continue
                w = int(self._cap.get(cv2.CAP_PROP_FRAME_WIDTH))
                h = int(self._cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
                fps = float(self._cap.get(cv2.CAP_PROP_FPS)) or 0.0
                self._meta.update(width=w, height=h, fps=fps)
                self._frame_interval = (1.0 / fps) if (self._is_file and fps > 0) else 0.0

            started = time.monotonic()
            ok, img = self._cap.read()
            if not ok or img is None:
                self._release()
                self._stop.wait(self.reconnect_s)
                continue

            self._publish(img, time.monotonic())

            if self._frame_interval:
                wait = self._frame_interval - (time.monotonic() - started)
                if wait > 0:
                    self._stop.wait(wait)


class UvcSource(_CaptureSource):
    """UVC 摄像头（PC 自带 / 深度相机的 RGB）取流，契约与 ``RtspSource`` 一致。

    * Windows 用 DirectShow 打开，比 MSMF 快且稳；Linux 用 V4L2；
    * 默认请求 MJPG：USB 2.0 的深度相机要同时跑 RGB + 深度，YUY2 480p 就
      把 480Mbps 占满了，MJPG 能省一半以上带宽；
    * ``index`` 可以是 ``0`` 或 ``"0"``（也可以传 ``"video=0"`` 之外的字符串，
      原样交给 OpenCV，方便以后接 GStreamer 管线）。

    打开失败不抛异常，线程按 ``reconnect_s`` 重试；``read(timeout)`` 一直返回
    None 时，调用方自己决定报错还是降级。
    """

    def __init__(self, index: int | str = 0, width: int = 640, height: int = 480,
                 fps: float = 30.0, reconnect_s: float = 1.0, mjpg: bool = True,
                 backend: str = "auto"):
        self.index = index
        self.reconnect_s = float(reconnect_s)
        self.mjpg = bool(mjpg)
        self._want = (int(width), int(height), float(fps))
        self._backend = backend
        super().__init__(f"uvc:{index}")

    # ---------------- 生命周期 ----------------
    def open(self) -> None:
        self._stop.clear()
        self._thread = threading.Thread(target=self._loop, name="uvc", daemon=True)
        self._thread.start()

    def close(self) -> None:
        self._stop.set()
        if self._thread:
            self._thread.join(timeout=2.0)
        self._release()

    # ---------------- 内部 ----------------
    def _resolve_source(self, cv2):
        """数字原样用；"astra"/"orbbec"/"auto"/设备名片段按 DirectShow 名称表解析成序号。

        重新插拔 USB 后摄像头序号会变（实测 Astra Pro 有时 0 有时 1），配置里
        写 "astra" 比写死数字稳。可选依赖 pygrabber，没有就退回原值。
        """
        import sys
        label = str(self.index).strip()
        if label.isdigit():
            return int(label)
        low = label.lower()
        names: list[str] = []
        if sys.platform.startswith("win"):
            try:
                from pygrabber.dshow_graph import FilterGraph
                names = list(FilterGraph().get_input_devices())
            except Exception:
                names = []
        if names:
            if low in ("astra", "orbbec"):
                for i, n in enumerate(names):
                    if "astra" in n.lower() or "orbbec" in n.lower():
                        return i
            elif low == "auto":
                return 0
            else:
                for i, n in enumerate(names):
                    if low in n.lower():
                        return i
        return self.index

    def _backend_ids(self, cv2) -> list[int]:
        """auto 时按顺序 try；Windows 先 DSHOW 再 MSMF。

        实测 ASTRA PRO 的 UVC（彩色）：DSHOW 可连续出帧；MSMF 能 open 但
        读帧报 -1072873822。注意 DSHOW 下不要设 CAP_PROP_BUFFERSIZE=1，
        会卡死在 read()。所以 DSHOW 优先，MSMF 兜底。
        """
        import sys
        if self._backend != "auto":
            return [getattr(cv2, f"CAP_{str(self._backend).upper()}", cv2.CAP_ANY)]
        if sys.platform.startswith("win"):
            return [cv2.CAP_DSHOW, cv2.CAP_MSMF]
        if sys.platform.startswith("linux"):
            return [cv2.CAP_V4L2]
        return [cv2.CAP_ANY]

    def _open_capture(self, cv2):
        import time as _time
        source = self._resolve_source(cv2)
        w, h, fps = self._want

        def _read_frame(cap, timeout):
            t0 = _time.monotonic()
            while _time.monotonic() - t0 < timeout:
                ok, img = cap.read()
                if ok and img is not None:
                    return img
                _time.sleep(0.02)
            return None

        for backend in self._backend_ids(cv2):
            cap = cv2.VideoCapture(source, backend)
            if not cap.isOpened():
                cap.release()
                continue
            # isOpened() 只说明拿到设备句柄：MSMF+Astra Pro 会出现 open 成功但
            # 永远读不到帧（OnReadSample 报 -1072873822），必须实际读出一帧才算数；
            # 读不到就换下一个后端（通常 DSHOW 能读）。冷启动首帧约 1s，给 5s 余量。
            img = _read_frame(cap, 5.0)
            if img is None:
                cap.release()
                continue
            # DSHOW 上每设一次属性都会触发重协商（实测 Astra Pro：H≈4.9s、
            # MJPG≈4.8s），所以只在需要时才设：默认已是目标分辨率就不设。
            cur_h, cur_w = img.shape[:2]
            if (cur_w, cur_h) != (w, h):
                cap.set(cv2.CAP_PROP_FRAME_WIDTH, w)
                cap.set(cv2.CAP_PROP_FRAME_HEIGHT, h)
                img = _read_frame(cap, 5.0)
                if img is None:
                    cap.release()
                    continue
            if self.mjpg:
                v = int(cap.get(cv2.CAP_PROP_FOURCC))
                cur = "".join(chr((v >> 8 * i) & 255) for i in range(4)).upper()
                if "MJPG" not in cur:
                    # 不要设 CAP_PROP_BUFFERSIZE：DSHOW + Astra Pro 设了会卡死在 read()
                    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
                    img = _read_frame(cap, 5.0)
                    if img is None:
                        cap.release()
                        continue
                    if (img.shape[1], img.shape[0]) != (w, h):
                        cap.set(cv2.CAP_PROP_FRAME_WIDTH, w)
                        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, h)
                        img = _read_frame(cap, 5.0)
                        if img is None:
                            cap.release()
                            continue
            return cap
        return None

    def _loop(self) -> None:
        import cv2
        while not self._stop.is_set():
            if self._cap is None:
                self._cap = self._open_capture(cv2)
                if self._cap is None:
                    self._stop.wait(self.reconnect_s)
                    continue
                w = int(self._cap.get(cv2.CAP_PROP_FRAME_WIDTH))
                h = int(self._cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
                fps = float(self._cap.get(cv2.CAP_PROP_FPS)) or 0.0
                self._meta.update(width=w, height=h, fps=fps)

            ok, img = self._cap.read()
            if not ok or img is None:
                # 刚 set 过 MJPG / 切流的 DSHOW 可能先空读几次，给 3s 宽限再判掉线
                t_grace = time.monotonic()
                while time.monotonic() - t_grace < 3.0 and not self._stop.is_set():
                    time.sleep(0.02)
                    ok, img = self._cap.read()
                    if ok and img is not None:
                        break
            if not ok or img is None:
                self._release()
                self._stop.wait(self.reconnect_s)
                continue

            self._publish(img, time.monotonic())


class FileFrameSource(_FrameSource):
    """读取视觉进程原子写出的最新 JPEG（如 ``runs/frame.jpg``），契约同 ``RtspSource``。

    为什么走文件而不是让面板再开一次 UVC：Astra Pro 的彩色通道被视觉进程独占，
    同一摄像头不能被两个进程同时打开；vision.demo 每帧写一张 JPEG（临时文件+替换），
    面板的编码线程盯着 mtime，有新图就解码并叠加坐标/原点。
    """

    def __init__(self, path: str, poll_s: float = 0.02):
        self.url = str(path or "")
        self.poll_s = max(0.005, float(poll_s))
        super().__init__(self.url)
        self._sig = None
        self._stamps: list[float] = []

    # ---------------- 生命周期 ----------------
    def open(self) -> None:
        if not self.url or (self._thread and self._thread.is_alive()):
            return
        self._stop.clear()
        self._thread = threading.Thread(target=self._loop, name="frame-file", daemon=True)
        self._thread.start()

    def close(self) -> None:
        self._stop.set()
        if self._thread:
            self._thread.join(timeout=2.0)
            self._thread = None

    # ---------------- 内部 ----------------
    def _loop(self) -> None:
        import cv2
        import numpy as np
        from pathlib import Path
        target = Path(self.url)
        while not self._stop.is_set():
            try:
                st = target.stat()
                sig = (st.st_mtime_ns, st.st_size)
                if sig != self._sig:
                    raw = target.read_bytes()
                    img = cv2.imdecode(np.frombuffer(raw, np.uint8), cv2.IMREAD_COLOR)
                    if img is not None:
                        self._sig = sig
                        now = time.monotonic()
                        self._publish(img, now)
                        self._stamps = [t for t in self._stamps if now - t <= 2.0]
                        self._stamps.append(now)
                        fps = 0.0
                        if len(self._stamps) >= 2:
                            span = max(1e-6, self._stamps[-1] - self._stamps[0])
                            fps = round((len(self._stamps) - 1) / span, 1)
                        h, w = img.shape[:2]
                        self._meta = {"url": self.url, "width": int(w), "height": int(h),
                                      "fps": float(fps)}
            except OSError:
                pass
            except Exception:
                pass
            self._stop.wait(self.poll_s)
