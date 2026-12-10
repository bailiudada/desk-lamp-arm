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


class RtspSource:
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
        self._cap = None
        self._thread: threading.Thread | None = None
        self._stop = threading.Event()
        self._lock = threading.Lock()
        self._frame: Frame | None = None
        self._seq = 0
        self._subs: list[Callable[[Frame], None]] = []
        self._meta = {"url": url, "width": 0, "height": 0, "fps": 0.0}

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
    def _release(self) -> None:
        if self._cap is not None:
            try:
                self._cap.release()
            except Exception:
                pass
            self._cap = None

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

            self._seq += 1
            fr = Frame(image=img, ts=time.monotonic(), index=self._seq)
            with self._lock:
                self._frame = fr
            for cb in self._subs:
                try:
                    cb(fr)
                except Exception:
                    pass

            if self._frame_interval:
                wait = self._frame_interval - (time.monotonic() - started)
                if wait > 0:
                    self._stop.wait(wait)

    # ---------------- 对外 ----------------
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


class UvcSource:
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
        self._cap = None
        self._thread: threading.Thread | None = None
        self._stop = threading.Event()
        self._lock = threading.Lock()
        self._frame: Frame | None = None
        self._seq = 0
        self._subs: list[Callable[[Frame], None]] = []
        self._meta = {"url": f"uvc:{index}", "width": 0, "height": 0, "fps": 0.0}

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
    def _release(self) -> None:
        if self._cap is not None:
            try:
                self._cap.release()
            except Exception:
                pass
            self._cap = None

    def _backend_id(self, cv2) -> int:
        import sys
        if self._backend != "auto":
            return getattr(cv2, f"CAP_{str(self._backend).upper()}", cv2.CAP_ANY)
        if sys.platform.startswith("win"):
            return cv2.CAP_DSHOW
        if sys.platform.startswith("linux"):
            return cv2.CAP_V4L2
        return cv2.CAP_ANY

    def _open_capture(self, cv2):
        source = int(self.index) if str(self.index).isdigit() else self.index
        cap = cv2.VideoCapture(source, self._backend_id(cv2))
        if not cap.isOpened():
            cap.release()
            return None
        w, h, fps = self._want
        if self.mjpg:
            cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, w)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, h)
        cap.set(cv2.CAP_PROP_FPS, fps)
        cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)      # 只要最新帧，别积压
        return cap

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
                self._release()
                self._stop.wait(self.reconnect_s)
                continue

            self._seq += 1
            fr = Frame(image=img, ts=time.monotonic(), index=self._seq)
            with self._lock:
                self._frame = fr
            for cb in self._subs:
                try:
                    cb(fr)
                except Exception:
                    pass

    # ---------------- 对外 ----------------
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

