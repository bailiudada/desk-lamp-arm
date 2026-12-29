"""设备状态轮询：把 ``status`` 与 ``get`` 两条文本命令的应答解析成面板要的 JSON。

为什么单独一条线程轮询
----------------------
HTTP 请求里现问设备会带来两个问题：设备离线时页面每次刷新都要等一次 TCP 超时；
多开几个浏览器标签会同时打设备，把 8266 那点带宽和固件主循环拖慢。
所以后台每秒问一次，HTTP 只读缓存。

``status`` 给模式/灯光/网络，``get`` 给**软位姿 + 四个关节角**（固件 0.4.0 的
``textPose()``），两者拼起来才是面板要的「机械臂角度」。``get`` 失败不影响
``status`` 的结果，面板照样能显示在线状态。
"""
from __future__ import annotations

import re
import threading
import time
from dataclasses import asdict, dataclass, field
from typing import Any

from ..world import ArmGeometry
from ..link.light import LEGACY_MAX

# 固件 textPose() / textStatus() 的实际输出（见 esp32/src/app/CommandService.cpp）
_RE_STATE = re.compile(r"state\s*=\s*([A-Za-z]+)", re.I)
_RE_POSE = re.compile(
    r"pose\s*=\s*\(\s*(-?\d+(?:\.\d+)?)\s*,\s*(-?\d+(?:\.\d+)?)\s*,\s*"
    r"(-?\d+(?:\.\d+)?)\s*\)\s*cm", re.I)
_RE_PITCH = re.compile(r"pitch\s*=\s*(-?\d+(?:\.\d+)?)", re.I)
_RE_JOINTS = re.compile(
    r"base\s*=\s*(-?\d+(?:\.\d+)?)\s+shoulder\s*=\s*(-?\d+(?:\.\d+)?)\s+"
    r"elbow\s*=\s*(-?\d+(?:\.\d+)?)\s+wrist\s*=\s*(-?\d+(?:\.\d+)?)", re.I)
_RE_IK = re.compile(r"ik\s*=\s*([A-Za-z_]+)", re.I)

_JOINT_KEYS = ("base", "shoulder", "elbow", "wrist")


def parse_pose_text(lines: list[str] | str) -> dict[str, Any]:
    """解析 ``get``（或 ``pose``/``joint`` 成功后的回显）的两行文本。

    返回空字典表示没有可识别内容，调用方不要把旧值当成新值。
    """
    text = "\n".join(lines) if isinstance(lines, (list, tuple)) else str(lines or "")
    if not text.strip():
        return {}

    out: dict[str, Any] = {}
    m = _RE_STATE.search(text)
    if m:
        out["state"] = m.group(1).upper()

    m = _RE_POSE.search(text)
    if m:
        out.update({
            "x": round(float(m.group(1)), 1),
            "y": round(float(m.group(2)), 1),
            "z": round(float(m.group(3)), 1),
        })
    m = _RE_PITCH.search(text)
    if m:
        out["pitch"] = round(float(m.group(1)), 1)

    m = _RE_JOINTS.search(text)
    if m:
        out["joints"] = {k: round(float(m.group(i + 1)), 1)
                         for i, k in enumerate(_JOINT_KEYS)}
    m = _RE_IK.search(text)
    if m:
        out["ik"] = m.group(1)

    if "x" in out and "pitch" in out:
        out["pose_known"] = True
    return out


@dataclass
class DeviceSnapshot:
    """某一时刻的设备快照。所有字段都可 JSON 化，前端不需要二次加工。"""

    ts: float = 0.0
    connected: bool | None = None       # None = 还没试过
    online: bool = False
    error: str = ""
    latency_ms: float = 0.0
    status: dict[str, Any] | None = None
    pose: dict[str, Any] | None = None
    joints: dict[str, float] = field(default_factory=dict)
    ik: str = ""
    last_ok: bool = True

    def to_dict(self) -> dict[str, Any]:
        now = time.time()
        data = asdict(self)
        data["age_s"] = round(now - self.ts, 2) if self.ts else None
        return data


class StatusCache:
    """后台轮询设备状态。``link`` 可为 None（``--offline`` 时面板照样能开）。"""

    def __init__(self, link, interval: float = 1.0, hub=None):
        self.link = link
        self.interval = max(0.2, float(interval))
        self.hub = hub
        self._lock = threading.RLock()
        self._snap = DeviceSnapshot(error="正在等待第一次状态…")
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self._prev_connected: bool | None = None
        self._prev_error = ""

    # ------------------------------------------------------------ 生命周期
    def start(self) -> None:
        if self._thread and self._thread.is_alive():
            return
        self._stop.clear()
        self._thread = threading.Thread(target=self._loop, name="panel-status",
                                        daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        if self._thread:
            self._thread.join(timeout=2.0)

    # ------------------------------------------------------------ 查询
    def snapshot(self) -> dict[str, Any]:
        with self._lock:
            return self._snap.to_dict()

    def raw(self) -> DeviceSnapshot:
        with self._lock:
            return self._snap

    # ------------------------------------------------------------ 轮询
    def _loop(self) -> None:
        while not self._stop.is_set():
            try:
                self.refresh_once()
            except Exception:              # 状态轮询线程不能因任何异常退出
                pass
            self._stop.wait(self.interval)

    def refresh_once(self) -> DeviceSnapshot:
        t0 = time.perf_counter()
        snap = DeviceSnapshot(ts=time.time())

        if self.link is None:
            snap.connected = False
            snap.online = False
            snap.error = "离线模式（未创建设备链路）"
            self._store(snap)
            return snap

        try:
            st = self.link.status()
            status_error = (getattr(self.link, "last_error", "") or "status 未确认"
                            if not getattr(self.link, "last_ok", True) else "")
        except Exception as exc:                       # 断线、超时、无链路
            snap.connected = False
            snap.online = False
            snap.error = f"设备不可达：{exc}"
            snap.latency_ms = round((time.perf_counter() - t0) * 1000, 1)
            self._store(snap)
            return snap

        status = {
            "arm": getattr(st, "arm", "") or "",
            "mode": getattr(st, "mode", "idle") or "idle",
            "busy": bool(getattr(st, "busy", False)),
            "pose_known": bool(getattr(st, "pose_known", False)),
            "alert_count": int(getattr(st, "alert_count", 0) or 0),
            "action": getattr(st, "action", "") or "",
            "light": {
                "brightness": int(getattr(st, "light_bri", 0) or 0),
                "bri_max": getattr(st, "bri_max", LEGACY_MAX),
                "cct": int(getattr(st, "light_cct", 50) or 0),
                "module": getattr(st, "light_module", "") or "",
            },
            "net": getattr(st, "net", "") or "",
            "l4": float(getattr(st, "l4", 0.0) or 0.0),
            "raw": (getattr(st, "raw", "") or "")[:1200],
        }

        pose: dict[str, Any] | None = None
        joints: dict[str, float] = {}
        ik = ""
        try:
            lines = self.link._cmd("get")
            parsed = parse_pose_text(lines)
            if parsed:
                joints = parsed.get("joints") or {}
                if parsed.get("pose_known") and status["pose_known"]:
                    axes = ("x", "y", "z", "pitch")
                    geometry = getattr(self.link, "geometry", None)
                    if not isinstance(geometry, ArmGeometry):
                        geometry = ArmGeometry(getattr(self.link, "desk_height_cm", 0.0))
                    tip = geometry.desk_pose(tuple(parsed[k] for k in axes), base_deg=joints.get("base"))
                    pose = dict(zip(axes, (round(value, 1) for value in tip)))
                ik = parsed.get("ik", "")
                if parsed.get("state"):
                    status["arm"] = parsed["state"]
        except Exception as exc:
            # get 失败不推翻 status：至少面板知道设备还在线
            status["pose_error"] = str(exc)[:160]

        status["pose"] = pose
        status["joints"] = joints
        status["ik"] = ik

        snap.connected = self._transport_connected()
        reply_error = status_error or status.get("pose_error") or (
            getattr(self.link, "last_error", "") or "get 未确认"
            if not getattr(self.link, "last_ok", True) else "")
        snap.online = bool(snap.connected and not reply_error)
        snap.status = status
        snap.pose = pose
        snap.joints = joints
        snap.ik = ik
        snap.last_ok = not reply_error
        snap.latency_ms = round((time.perf_counter() - t0) * 1000, 1)
        if not snap.last_ok:
            snap.error = str(reply_error)
        self._store(snap)
        return snap

    def _transport_connected(self) -> bool | None:
        transport = getattr(self.link, "_t", None)
        connected = getattr(transport, "connected", None)
        if isinstance(connected, bool):
            return connected
        return True

    # ------------------------------------------------------------ 内部
    def _store(self, snap: DeviceSnapshot) -> None:
        with self._lock:
            self._snap = snap
            prev, prev_err = self._prev_connected, self._prev_error
            self._prev_connected = snap.connected
            self._prev_error = snap.error

        if self.hub is None:
            return
        # 只在状态翻转时记日志，断线期间不刷屏
        if snap.connected is True and prev is not True:
            net = (snap.status or {}).get("net") or ""
            self.hub.log("LINK", f"设备已连接 {net}".strip(), level="success")
        elif snap.connected is False and prev is True:
            self.hub.log("LINK", f"设备断开：{snap.error or '连接丢失'}", level="warn")
        elif snap.connected is False and prev is None:
            self.hub.log("LINK", f"设备未连接：{snap.error or '等待设备上电'}",
                         level="warn")
        elif snap.error and snap.error != prev_err and snap.connected is not False:
            self.hub.log("LINK", snap.error, level="warn")
