"""面板的事件总线与视觉叠加数据缓存。

面板只做两件事：**把链路正在干什么显示出来**，以及**把人的操作送下去**。
这个模块负责前者里「事件」和「视觉叠加」两路数据的汇集，不依赖 FastAPI，
所以可以单独跑单测（``tests/test_panel.py``）。

设计约束
--------
* 事件环形缓冲固定长度：浏览器断线重连后能补最近 N 条，进程内存有上限。
* 每个 WebSocket 订阅者一条有界队列：客户端慢就丢**最旧**的，绝不阻塞设备线程。
  ``DeviceLink._emit()`` 是在收包线程里同步回调的，这里一旦阻塞，整个链路都会卡住。
* 叠加数据（检测框 / 17 点骨架）由 S02 或演示脚本 POST 进来，超过 TTL 自动标记过期，
  画面上会显式提示，不会把上一帧的框当成「现在还看得到」。
"""
from __future__ import annotations

import math
import re
from datetime import datetime
from pathlib import Path
import queue
import threading
import time
from collections import deque
from dataclasses import dataclass, field
from typing import Any

from ..brain.brain import ARM_ACTIONS
from ..link.focus import FOCUS_MAX
from ..world import ArmGeometry

PANEL_VERSION = "1.3.1"

# 设备事件 -> 人话。面板不是日志查看器，看到 EVT 还得查文档就失去意义了。
_EVENT_TEXT = {
    "arm.arrived": "机械臂到位",
    "arm.synced": "机械臂已同步",
    "arm.done": "动作完成",
    "arm.breathe_stopped": "已停止呼吸循环，准备执行新动作",
    "hunch": "驼背提醒",
    "mode": "模式切换",
    "say": "请求播报",
    "fault": "故障",
    "net": "网络变化",
    "object": "视觉投递物体",
    "lost": "视觉丢失目标",
}

# 日志级别只留四档，前端不再做二次解释
LEVELS = ("info", "success", "warn", "error")


@dataclass
class PanelEvent:
    """一条给面板看的事件。``seq`` 单调递增，前端用它断线补拉。"""

    seq: int
    ts: float
    kind: str          # event / command / log / system / chat
    level: str         # info / success / warn / error
    source: str        # EVT / CMD / PANEL / BRAIN / TOOL / VISION
    text: str
    name: str = ""
    data: dict[str, Any] = field(default_factory=dict)

    def to_dict(self) -> dict[str, Any]:
        return {
            "seq": self.seq,
            "ts": round(self.ts, 3),
            "kind": self.kind,
            "level": self.level if self.level in LEVELS else "info",
            "source": self.source,
            "text": self.text,
            "name": self.name,
            "data": self.data,
        }


def describe_device_event(name: str, args: list[str], *, desk_h: float = 0,
                          geometry: ArmGeometry | None = None) -> str:
    """把 ``EVT`` 行翻译成一句中文。参数怎么读写在协议文档里，这里只做展示。"""
    label = _EVENT_TEXT.get(name, name)
    a = [str(x) for x in (args or [])]

    if name in ("arm.arrived", "arm.synced") and len(a) >= 4:
        try:
            x, y, z, pitch = (geometry or ArmGeometry(desk_h)).event_pose(a)
        except ValueError:
            return f"{label}（固件系 Z={a[2]}）"
        return f"{label}（桌面系 x={x}, y={y}, z={z}）pitch={pitch}"
    if name == "arm.done":
        if not a:
            return label
        return f"{label}：{ARM_ACTIONS.get(a[0], a[0])}"
    if name == "hunch":
        return f"{label}：本次上电第 {a[0]} 次" if a else label
    if name == "mode" and a:
        return f"{label} → {a[0]}"
    if name == "say":
        return f"{label}：「{' '.join(a)}」"
    if name == "fault":
        return f"{label}：{' '.join(a)}" if a else label
    if name == "net":
        return f"{label}：{' '.join(a)}" if a else label
    if name in ("object", "lost") and a:
        return f"{label}：{' '.join(a)}"
    return f"{label}：{' '.join(a)}" if a else label


def normalize_overlay(payload: dict) -> dict:
    """校验并裁剪外部送进来的叠加数据。

    只接受两种数据：检测框（像素坐标）和 17 点人体骨架（COCO 顺序）。
    坏数据直接丢掉该项，不抛异常——面板不能因为视觉侧发了一帧脏数据就挂掉。
    """
    if not isinstance(payload, dict):
        payload = {}
    out: dict[str, Any] = {
        "detections": [],
        "pose": None,
        "frame": None,
        "source": str(payload.get("source") or "")[:32],
        "ts": time.time(),
    }
    try:
        raw_ts = float(payload.get("ts"))          # 视觉进程给出的采帧时间
        if math.isfinite(raw_ts) and raw_ts > 0:
            out["ts"] = raw_ts
    except (TypeError, ValueError):
        pass
    origin = payload.get("origin")
    if isinstance(origin, dict):
        # 原点/三轴像素投影（见 panel/origin.py）：只留需要的数值字段
        try:
            def _pt(v):
                return [float(v[0]), float(v[1])]
            out["origin"] = {
                "origin": _pt(origin["origin"]),
                "x": _pt(origin["x"]),
                "y": _pt(origin["y"]),
                "z": _pt(origin["z"]),
                "label": str(origin.get("label") or "原点")[:40],
                "length_cm": float(origin.get("length_cm", 8.0)),
            }
        except (KeyError, TypeError, ValueError, IndexError):
            pass

    frame = payload.get("frame")
    if not isinstance(frame, dict):
        frame = {}
    try:
        fw, fh = int(frame.get("width", 0)), int(frame.get("height", 0))
        if fw > 0 and fh > 0:
            out["frame"] = {"width": fw, "height": fh}
    except (TypeError, ValueError):
        pass

    def _opt_float(v):
        if v is None:
            return None
        try:
            f = float(v)
        except (TypeError, ValueError):
            return None
        return round(f, 2) if math.isfinite(f) else None

    for item in (payload.get("detections") or [])[:50]:
        if not isinstance(item, dict):
            continue
        try:
            name = str(item.get("name") or "?")[:32]
            conf = max(0.0, min(1.0, float(item.get("conf", 0.0))))
            box = item.get("box", item.get("bbox"))
            box_out = None
            if isinstance(box, (list, tuple)) and len(box) == 4:
                box_out = [int(round(float(v))) for v in box]
            x = _opt_float(item.get("x"))
            y = _opt_float(item.get("y"))
            z = _opt_float(item.get("z", 0.0) if x is not None else item.get("z"))
            valid_raw = item.get("valid")
            valid = bool(valid_raw) if valid_raw is not None else (x is not None)
            det = {
                "name": name,
                "conf": round(conf, 3),
                "box": box_out,
                "x": x if valid else None,
                "y": y if valid else None,
                "z": z if valid else None,
                "valid": bool(valid),
            }
            reason = item.get("reason")
            if reason:
                det["reason"] = str(reason)[:24]
            if isinstance(item.get("n_points"), (int, float)):
                det["n_points"] = int(item["n_points"])
            if item.get("stable") is not None:
                det["stable"] = bool(item.get("stable"))
            n_samples = item.get("n_samples")
            if isinstance(n_samples, (int, float)):
                det["n_samples"] = int(n_samples)
            out["detections"].append(det)
        except (TypeError, ValueError):
            continue

    pose = payload.get("pose")
    if isinstance(pose, dict):
        pts = pose.get("landmarks") or pose.get("keypoints") or pose.get("points") or []
        landmarks: list[list[float]] = []
        for p in list(pts)[:17]:
            try:
                if isinstance(p, dict):
                    landmarks.append([float(p.get("x", 0)), float(p.get("y", 0)),
                                      float(p.get("visibility", p.get("v", 1.0)))])
                elif isinstance(p, (list, tuple)) and len(p) >= 2:
                    vis = float(p[2]) if len(p) > 2 else 1.0
                    landmarks.append([float(p[0]), float(p[1]), vis])
            except (TypeError, ValueError):
                continue
        if landmarks:
            try:
                angle = float(pose.get("angle", 0.0))
            except (TypeError, ValueError):
                angle = 0.0
            out["pose"] = {
                "landmarks": landmarks,
                "angle": round(angle, 1),
                "status": str(pose.get("status") or "")[:16],
            }
            face, pixel = pose.get("face_desk"), pose.get("face_px")
            if isinstance(face, dict) and isinstance(pixel, (list, tuple)) and len(pixel) == 2:
                try:
                    out["pose"].update(face_px=[float(value) for value in pixel],
                                       face_desk={axis: float(face[axis]) for axis in "xyz"})
                except (KeyError, TypeError, ValueError):
                    pass

    return out


class SessionLog:
    """专用写线程，避免设备收包等待磁盘。每个事件写一行并立即刷新。"""

    def __init__(self, directory: Path):
        directory.mkdir(parents=True, exist_ok=True)
        self.path = directory / datetime.now().strftime("lamp-%Y%m%d-%H%M%S-%f.log")
        self.error = ""
        self.queue = queue.SimpleQueue()
        self.file = self.path.open("x", encoding="utf-8", buffering=1)
        self.thread = threading.Thread(target=self._run, name="lamp-log", daemon=True)
        self.thread.start()

    def _run(self):
        try:
            with self.file as stream:
                while True:
                    ev = self.queue.get()
                    if ev is None:
                        return
                    stamp = datetime.fromtimestamp(ev.ts).isoformat(" ", timespec="milliseconds")
                    text = ev.text.replace("\r", " ").replace("\n", " ")
                    text = re.sub(r"(?i)\b(sk-[\w-]{8,}|bearer\s+\S+|(?:token|api[_-]?key|password)\s*[:=]\s*\S+)", "[已隐藏]", text)
                    stream.write(f"{stamp} #{ev.seq} {ev.level.upper()} {ev.source} {text}\n")
        except Exception as exc:
            self.error = str(exc)
            print(f"[panel] 日志写入失败：{exc}", flush=True)

    def close(self):
        self.queue.put(None)
        self.thread.join(timeout=3)


class PanelHub:
    """线程安全的事件环 + 叠加数据槽。

    ``publish()`` 可以从任意线程调用；订阅者只拿到自己的队列。
    """

    def __init__(self, event_limit: int = 800, overlay_ttl_s: float = 3.0, desk_h: float = 0,
                 geometry: ArmGeometry | None = None):
        self.geometry = geometry or ArmGeometry(desk_h)
        self.event_limit = max(100, int(event_limit))
        self.overlay_ttl_s = float(overlay_ttl_s)
        self.started_at = time.time()

        self._lock = threading.RLock()
        self._events: deque[PanelEvent] = deque(maxlen=self.event_limit)
        self._seq = 0
        self.archive = None
        self.log_error = ""
        self._subs: list[queue.Queue] = []

        self._overlay: dict | None = None
        self._overlay_ts = 0.0
        self._overlay_seq = 0

        self.counts = {"events": 0, "commands": 0, "warnings": 0, "errors": 0}

    # ------------------------------------------------------------ 事件
    def start_log(self, directory: Path):
        try:
            self.archive = SessionLog(directory)
        except OSError as exc:
            self.log_error = str(exc)
            self.log("PANEL", f"日志文件创建失败：{exc}", level="error")
            return
        self.log("PANEL", f"本轮日志 {self.archive.path.name}")

    def stop_log(self):
        with self._lock:
            archive, self.archive = self.archive, None
        if archive is not None:
            archive.close()

    def publish(self, kind: str, level: str, source: str, text: str,
                name: str = "", data: dict | None = None) -> PanelEvent:
        text = str(text or "")[:800]
        with self._lock:
            self._seq += 1
            ev = PanelEvent(seq=self._seq, ts=time.time(), kind=kind, level=level,
                            source=source, text=text, name=name, data=data or {})
            self._events.append(ev)
            if self.archive is not None and not self.archive.error:
                self.archive.queue.put(ev)
            if kind == "event":
                self.counts["events"] += 1
            elif kind == "command":
                self.counts["commands"] += 1
            if level == "warn":
                self.counts["warnings"] += 1
            elif level == "error":
                self.counts["errors"] += 1
            subs = list(self._subs)

        for q in subs:
            try:
                q.put_nowait(ev.to_dict())
            except queue.Full:
                # 客户端太慢：丢掉它队列里最旧的一条，再放新的。丢事件不能丢链路。
                try:
                    q.get_nowait()
                    q.put_nowait(ev.to_dict())
                except (queue.Empty, queue.Full):
                    pass
        return ev

    def log(self, source: str, text: str, level: str = "info",
            kind: str = "log", name: str = "", data: dict | None = None) -> PanelEvent:
        return self.publish(kind, level, source, text, name=name, data=data)

    def on_device_event(self, ev) -> None:
        """``DeviceLink.subscribe()`` 的回调。参数是 link.device_link.Event。"""
        name = getattr(ev, "name", "unknown")
        args = list(getattr(ev, "args", []) or [])
        level = "warn" if name in ("fault", "hunch") else "info"
        self.publish("event", level, "EVT", describe_device_event(name, args, geometry=self.geometry),
                     name=name, data={"args": args})

    def recent(self, after: int = 0, limit: int = 200) -> list[dict]:
        limit = max(1, min(1000, int(limit)))
        after = max(0, int(after))
        with self._lock:
            rows = [e.to_dict() for e in self._events if e.seq > after]
        return rows[-limit:]

    def last_seq(self) -> int:
        with self._lock:
            return self._seq

    def clear(self) -> None:
        with self._lock:
            self._events.clear()

    def subscribe(self) -> queue.Queue:
        q: queue.Queue = queue.Queue(maxsize=256)
        with self._lock:
            self._subs.append(q)
        return q

    def unsubscribe(self, q: queue.Queue) -> None:
        with self._lock:
            try:
                self._subs.remove(q)
            except ValueError:
                pass

    @property
    def client_count(self) -> int:
        with self._lock:
            return len(self._subs)

    # ------------------------------------------------------------ 视觉叠加
    def set_overlay(self, payload: dict) -> dict:
        data = normalize_overlay(payload or {})
        with self._lock:
            prev = self._overlay
            self._overlay = data
            self._overlay_ts = data["ts"]
            self._overlay_seq += 1
            seq = self._overlay_seq
            changed = (prev is None
                       or len(prev.get("detections") or []) != len(data["detections"])
                       or bool(prev.get("pose")) != bool(data["pose"]))
        # 10Hz 的叠加刷新不能每条都写日志，只在「第一次看到 / 目标数变化」时记一条
        n = len(data["detections"])
        if n and changed:
            self.publish("log", "info", "VISION",
                         f"视觉叠加：{n} 个目标" + ("，含骨架" if data["pose"] else ""),
                         data={"seq": seq})
        return self.overlay_summary()

    def overlay(self, ttl: float | None = None) -> dict | None:
        """取当前叠加数据；超时返回 None（画面会提示数据过期）。"""
        ttl = self.overlay_ttl_s if ttl is None else float(ttl)
        with self._lock:
            if self._overlay is None:
                return None
            if time.time() - self._overlay_ts > ttl:
                return None
            data = dict(self._overlay)
            data["detections"] = list(self._overlay.get("detections") or [])
            pose = self._overlay.get("pose")
            data["pose"] = dict(pose) if pose else None
            data["age_s"] = round(time.time() - self._overlay_ts, 2)
            return data

    def overlay_summary(self) -> dict:
        with self._lock:
            if self._overlay is None:
                return {"detections": [], "count": 0, "pose": None, "angle": None,
                        "age_s": None, "stale": True, "seq": 0}
            age = time.time() - self._overlay_ts
            data = self._overlay
            pose = data.get("pose") or {}
            return {
                "detections": list(data.get("detections") or []),
                "count": len(data.get("detections") or []),
                "pose": bool(pose),
                "angle": pose.get("angle"),
                "age_s": round(age, 2),
                "stale": age > self.overlay_ttl_s,
                "seq": self._overlay_seq,
                "source": data.get("source", ""),
            }

    # ------------------------------------------------------------ 汇总
    def stats(self) -> dict:
        with self._lock:
            return {
                "version": PANEL_VERSION,
                "focus_max": FOCUS_MAX,
                "uptime_s": round(time.time() - self.started_at, 1),
                "clients": len(self._subs),
                "events": self._seq,
                "overlay_seq": self._overlay_seq,
                "counts": dict(self.counts),
            }
