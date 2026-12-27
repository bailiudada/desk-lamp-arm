"""面板的视频编码线程：只拉最新帧、限速、叠加、编码，一份 JPEG 喂所有浏览器。

三个必须守住的点（也是 ``panel/README.md`` 里写的坑）：

1. **不再开一路 RTSP。** 帧来自 ``rt.video.read(0)``，和视觉共用同一个 ``RtspSource``。
2. **只推最新帧、限速。** 25fps 的 JPEG 全推给浏览器很吃 CPU；默认 10fps、质量 70。
   处理不过来就丢旧帧，绝不排队——面板要的是「现在」。
3. **没有画面时也推占位图。** 否则 ``<img src="/stream.mjpg">`` 会一直处于半连接状态，
   浏览器看起来像卡死，现场会误判成面板挂了。
"""
from __future__ import annotations

import json
import threading
import time
from collections import deque
from datetime import datetime
from pathlib import Path
from typing import Any

from .draw import OverlayRenderer
from .hub import normalize_overlay
from .origin import load_origin


class VisionStateOverlay:
    """直接读视觉进程写出的 ``runs/state.json`` 作为面板叠加层数据。

    S02 的 vision.demo 不是 POST /api/overlay，而是把最新一帧原子写进 state 文件；
    面板在这里兜底读取（检测框 + 坐标 + 骨架），并把桌面原点/三轴投影一起带上。
    """

    def __init__(self, path=None, max_age: float = 3.0, origin_path=None):
        self.path = Path(path) if path else None
        self.max_age = float(max_age)
        self.origin_path = Path(origin_path) if origin_path else None
        self._mtime = None
        self._data: dict | None = None
        self._origin = None
        self._origin_mtime = None

    def _origin_now(self):
        if self.origin_path is None:
            return None
        try:
            m = self.origin_path.stat().st_mtime_ns
        except OSError:
            return None
        if m != self._origin_mtime:
            self._origin = load_origin(self.origin_path)
            self._origin_mtime = m
        return self._origin

    def get(self) -> dict | None:
        if self.path is None:
            return None
        try:
            st = self.path.stat()
            if st.st_mtime_ns != self._mtime:
                raw = json.loads(self.path.read_text(encoding="utf-8"))
                if isinstance(raw, dict):
                    self._data = raw
                    self._mtime = st.st_mtime_ns
        except (OSError, ValueError):
            return None
        if not self._data:
            return None
        try:
            ts = float(self._data.get("ts") or 0.0)
        except (TypeError, ValueError):
            ts = 0.0
        age = time.time() - ts
        if age > self.max_age or age < -5.0:
            return None
        payload = dict(self._data)
        payload["source"] = "vision"
        origin = self._origin_now()
        if origin:
            payload["origin"] = origin
        data = normalize_overlay(payload)
        data["age_s"] = round(max(0.0, age), 2)
        return data


def _mask_url(url: str) -> str:
    """藏掉 RTSP 里的 password 参数，日志和界面里不要出现明文。"""
    import re
    return re.sub(r"(password=)[^&]*", r"\1***", str(url or ""))


class FrameEncoder:
    """后台编码线程。对外只有 ``start/stop/latest/wait_jpeg/meta``。"""

    def __init__(self, video, hub, cache=None, renderer: OverlayRenderer | None = None,
                 fps: float = 10.0, max_width: int = 960, jpeg_quality: int = 70,
                 rt=None, overlay_source=None):
        self.video = video
        self.hub = hub
        self.cache = cache
        self._rt = rt
        self.overlay_source = overlay_source
        self.renderer = renderer or OverlayRenderer(max_width=max_width,
                                                    jpeg_quality=jpeg_quality)
        self.fps = max(1.0, min(30.0, float(fps)))
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None

        self._cond = threading.Condition()
        self._jpeg: bytes | None = None
        self._frame_id = 0
        self._meta: dict[str, Any] = {
            "online": False, "width": 0, "height": 0, "fps": 0.0,
            "source_fps": 0.0, "index": 0, "age_s": None,
            "bytes": 0, "url": "", "status": "starting",
        }
        self._ts: deque[float] = deque(maxlen=240)
        self._last_frame_ts = 0.0
        self._last_index = -1
        self._placeholder_key = ""
        self._placeholder_jpeg = b""

    # ------------------------------------------------------------ 生命周期
    def start(self) -> None:
        if self._thread and self._thread.is_alive():
            return
        self._stop.clear()
        self._thread = threading.Thread(target=self._loop, name="panel-video",
                                        daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        if self._thread:
            self._thread.join(timeout=3.0)

    # ------------------------------------------------------------ 对外
    def latest(self) -> tuple[int, bytes | None, dict]:
        with self._cond:
            return self._frame_id, self._jpeg, dict(self._meta)

    def wait_jpeg(self, last_id: int, timeout: float = 2.0
                  ) -> tuple[int, bytes] | None:
        """等一张新图。超时返回 None，调用方（MJPEG 流）会断开让浏览器重连。"""
        deadline = time.monotonic() + max(0.1, timeout)
        with self._cond:
            while self._frame_id == last_id:
                remain = deadline - time.monotonic()
                if remain <= 0:
                    return None
                self._cond.wait(remain)
            if self._jpeg is None:
                return None
            return self._frame_id, self._jpeg

    def meta(self) -> dict:
        with self._cond:
            return dict(self._meta)

    # ------------------------------------------------------------ 内部
    def _loop(self) -> None:
        interval = 1.0 / self.fps
        while not self._stop.is_set():
            t0 = time.monotonic()
            frame = None
            if self.video is not None:
                try:
                    frame = self.video.read(0.0)
                except Exception:
                    frame = None

            if frame is not None and getattr(frame, "index", -1) != self._last_index:
                self._last_index = getattr(frame, "index", self._last_index + 1)
                self._last_frame_ts = time.monotonic()
                self._ts.append(self._last_frame_ts)
                self._encode(frame)
            else:
                idle = time.monotonic() - self._last_frame_ts if self._last_frame_ts else 999.0
                if idle > 1.2:
                    self._encode_placeholder(idle)

            elapsed = time.monotonic() - t0
            self._stop.wait(max(0.0, interval - elapsed))

    def _measured_fps(self) -> float:
        now = time.monotonic()
        recent = [t for t in self._ts if now - t <= 2.0]
        if len(recent) < 2:
            return float(len(recent))
        span = max(1e-6, recent[-1] - recent[0])
        return round((len(recent) - 1) / span, 1)

    def current_overlay(self) -> dict | None:
        """叠加层数据：优先 hub（/api/overlay），没有或过期时读视觉进程的 state 文件。"""
        overlay = None
        if self.hub is not None:
            try:
                overlay = self.hub.overlay()
            except Exception:
                overlay = None
        if overlay is not None:
            return overlay
        if self.overlay_source is not None:
            try:
                return self.overlay_source.get()
            except Exception:
                return None
        return None

    def _info(self, overlay=None) -> dict:
        snap = self.cache.snapshot() if self.cache is not None else {}
        status = (snap or {}).get("status") or {}
        pose = (snap or {}).get("pose") or {}
        summary = self.hub.overlay_summary() if self.hub else {}
        if overlay is None:
            overlay = self.current_overlay()
            if overlay is not None:
                summary = {"count": len(overlay.get("detections") or []),
                           "age_s": overlay.get("age_s")}

        light = status.get("light") or {}
        light_text = "—"
        if light:
            light_text = f"{light.get('brightness', 0)}/{light.get('cct', 0)}"

        pose_text = "—"
        if pose:
            try:
                pose_text = ("(%.0f, %.0f, %.0f) %.0f°"
                             % (float(pose.get("x", 0)), float(pose.get("y", 0)),
                                float(pose.get("z", 0)), float(pose.get("pitch", 0))))
            except (TypeError, ValueError):
                pose_text = "—"

        mode = status.get("mode") or ""
        last_event = ""
        rt = getattr(self, "_rt", None)
        if rt is not None:
            try:
                last_event = rt.ctx.state.last_event
            except Exception:
                last_event = ""

        return {
            "device_online": bool((snap or {}).get("online")),
            "mode": mode,
            "light": light_text,
            "pose": pose_text,
            "last_event": last_event,
            "vision_count": summary.get("count", 0),
            "overlay_age": summary.get("age_s") if not overlay else None,
            "fps": self._measured_fps(),
            "now": datetime.now(),
        }

    def _encode(self, frame) -> None:
        image = frame.image
        h, w = image.shape[:2]
        overlay = self.current_overlay()
        info = self._info(overlay)
        info["fps"] = self._measured_fps()
        data = self.renderer.annotate(image, overlay, info)
        if not data:
            return
        meta = {
            "online": True,
            "width": int(w),
            "height": int(h),
            "fps": self._measured_fps(),
            "source_fps": float(getattr(self.video, "meta", {}).get("fps", 0.0) or 0.0),
            "index": int(getattr(frame, "index", 0)),
            "age_s": round(max(0.0, time.monotonic() - getattr(frame, "ts", time.monotonic())), 2),
            "bytes": len(data),
            "url": _mask_url(getattr(self.video, "meta", {}).get("url", "")),
            "status": "live",
        }
        self._publish(data, meta)

    def _encode_placeholder(self, idle: float) -> None:
        detail = "等待视觉进程写出的画面（runs/frame.jpg）"
        hint = "检查 vision.demo --video-out runs/frame.jpg 是否在跑"
        key = "offline"
        if self.video is None or not getattr(self.video, "url", ""):
            title = "未配置摄像头"
            detail = "camera 未配置视频源"
            hint = "本页面仍可看状态、调灯光、用文字对话"
            key = "novideo"
        else:
            title = "摄像头离线"
            hint = _mask_url(getattr(self.video, "meta", {}).get("url", "")) or hint
            key = "offline"

        if key != self._placeholder_key:
            self._placeholder_jpeg = self.renderer.placeholder(title, detail, hint)
            self._placeholder_key = key
        data = self._placeholder_jpeg
        if not data:
            return
        meta = {
            "online": False,
            "width": 960,
            "height": 540,
            "fps": self._measured_fps(),
            "source_fps": 0.0,
            "index": self._last_index,
            "age_s": round(idle, 2),
            "bytes": len(data),
            "url": _mask_url(getattr(self.video, "meta", {}).get("url", "")
                             if self.video is not None else ""),
            "status": "offline",
        }
        self._publish(data, meta)

    def _publish(self, data: bytes, meta: dict) -> None:
        with self._cond:
            self._frame_id += 1
            self._jpeg = data
            meta["ts"] = round(time.time(), 3)
            self._meta = meta
            self._cond.notify_all()
