"""串口状态桥：把 ESP32 主控的文本回执解析成查看器能用的状态字典。

``poll()`` 只发只读命令 ``get``，并被动收集 ``EVT``，**不会下发任何运动/灯光命令**。
唯一的例外是显式调用的 ``move_to()``：只有服务以 ``--allow-motion`` 启动时才会被
``/api/move`` 调用（见 ``server.py``）。默认模式开着查看器不会改变设备状态。

固件 ``get`` 实际返回：
    state=IDLE  pose=(15.0, 0.0, 3.0)cm  pitch=-49.0
       base=0.0  shoulder=115.7  elbow=-88.5  wrist=-76.2  ik=OK
    OK get
"""
from __future__ import annotations

import re
import threading
import time
from typing import Any

_POSE_RE = re.compile(
    r"pose=\(([-+]?\d+(?:\.\d+)?),\s*([-+]?\d+(?:\.\d+)?),\s*"
    r"([-+]?\d+(?:\.\d+)?)\)cm\s+pitch=([-+]?\d+(?:\.\d+)?)")
_JOINT_RE = re.compile(
    r"base=([-+]?\d+(?:\.\d+)?)\s+shoulder=([-+]?\d+(?:\.\d+)?)\s+"
    r"elbow=([-+]?\d+(?:\.\d+)?)\s+wrist=([-+]?\d+(?:\.\d+)?)\s+ik=(\w+)")
_STATE_RE = re.compile(r"state=(\w+)")
_ARRIVED_RE = re.compile(
    r"EVT\s+arm\.arrived\s+([-+]?\d+(?:\.\d+)?)\s+([-+]?\d+(?:\.\d+)?)\s+"
    r"([-+]?\d+(?:\.\d+)?)\s+([-+]?\d+(?:\.\d+)?)")


# 与 host/config/settings.yaml 的 safety.pose_bounds 一致；pitch 上限按固件
# pose 命令只接受 [-90, 0] 收紧到 0。配置读不到时用这份兜底。
DEFAULT_BOUNDS: dict[str, tuple[float, float]] = {
    "x": (5.0, 35.0), "y": (-25.0, 25.0),
    "z": (-2.0, 20.0), "pitch": (-80.0, 0.0),
}


def pose_bounds() -> dict[str, tuple[float, float]]:
    """从配置读安全边界；失败时回落常量，绝不因为配置文件坏了就放开限制。"""
    try:
        from lamp_host.config import settings
        raw = settings.get(settings.load(), "safety.pose_bounds", {}) or {}
        out = {}
        for key, (lo, hi) in DEFAULT_BOUNDS.items():
            v = raw.get(key)
            if isinstance(v, (list, tuple)) and len(v) == 2:
                lo = max(lo, float(v[0]))
                hi = min(hi, float(v[1]))
            out[key] = (lo, hi)
        return out
    except Exception:
        return dict(DEFAULT_BOUNDS)


def desk_height() -> float:
    """h 只从 lamp_host.world 取，调试器不许自己写 ±h。"""
    from lamp_host.world import desk_height_cm
    return desk_height_cm()


def parse_get(text: str) -> dict[str, Any] | None:
    """解析一次 get 回执；字段不全时返回 None，绝不猜值。"""
    pose = _POSE_RE.search(text)
    joints = _JOINT_RE.search(text)
    if not pose or not joints:
        return None
    state = _STATE_RE.search(text)
    return {
        "source": "serial",
        "connected": True,
        "state": state.group(1) if state else "UNKNOWN",
        "pose": dict(zip(("x", "y", "z", "pitch"), (float(v) for v in pose.groups()))),
        "joints": dict(zip(("base", "shoulder", "elbow", "wrist"),
                           (float(v) for v in joints.groups()[:4]))),
        "ik": joints.group(5),
        "ts": time.time(),
    }


def parse_arrived(line: str) -> dict[str, float] | None:
    """解析 EVT arm.arrived，用于记录“请求 vs 实际到达”。"""
    m = _ARRIVED_RE.search(line)
    if not m:
        return None
    return dict(zip(("x", "y", "z", "pitch"), (float(v) for v in m.groups())))


def simulated_state() -> dict[str, Any]:
    """无串口时的演示姿态：2026-12-14 实机 get 回读值。"""
    return {
        "source": "demo",
        "connected": False,
        "state": "IDLE",
        "pose": {"x": 15.0, "y": 0.0, "z": 3.0, "pitch": -49.0},
        "joints": {"base": 0.0, "shoulder": 115.7, "elbow": -88.5, "wrist": -76.2},
        "ik": "OK",
        "ts": time.time(),
    }


class ArmBridge:
    """持有一个串口，按 10Hz 量级轮询；poll 与 move_to 用同一把锁互斥。"""

    def __init__(self, port: str | None, baud: int = 115200, timeout: float = 0.08):
        self.port = port
        self.baud = int(baud)
        self.timeout = float(timeout)
        self._serial = None
        self._buffer = bytearray()
        self._lock = threading.RLock()
        self.last_event: dict[str, float] | None = None

    def open(self) -> bool:
        if not self.port:
            return False
        try:
            from serial import Serial
        except ImportError as exc:
            raise RuntimeError("需要 pyserial：pip install pyserial") from exc
        self._serial = Serial(port=None, baudrate=self.baud, timeout=self.timeout,
                              write_timeout=0.3, dsrdtr=False, rtscts=False)
        self._serial.port = self.port
        self._serial.open()
        time.sleep(0.25)
        self._serial.reset_input_buffer()
        return True

    def _read_lines(self, wait_s: float) -> list[str]:
        if self._serial is None:
            return []
        end = time.monotonic() + wait_s
        lines: list[str] = []
        while time.monotonic() < end:
            chunk = self._serial.read(max(1, self._serial.in_waiting or 1))
            if not chunk:
                continue
            self._buffer.extend(chunk)
            while b"\n" in self._buffer:
                raw, _, rest = bytes(self._buffer).partition(b"\n")
                self._buffer[:] = rest
                line = raw.decode("utf-8", "replace").rstrip("\r")
                lines.append(line)
                ev = parse_arrived(line)
                if ev:
                    self.last_event = ev
        return lines

    def poll(self, wait_s: float = 0.35) -> dict[str, Any]:
        if self._serial is None:
            return simulated_state()
        with self._lock:
            self._read_lines(0.01)
            self._serial.write(b"get\n")
            text = "\n".join(self._read_lines(wait_s))
        parsed = parse_get(text)
        if parsed is None:
            return {"source": "serial", "connected": False, "state": "UNKNOWN",
                    "pose": None, "joints": None, "ik": "NO_REPLY", "ts": time.time()}
        parsed["last_event"] = self.last_event
        return parsed

    def move_to(self, x: float, y: float, z_desk: float, pitch: float,
                ms: int = 1500) -> dict[str, Any]:
        """显式下发一次 ``pose``：``z_desk`` 是桌面系 D，越界检查也在 D 系做。

        这是本模块**唯一**会写运动命令的地方，且只能由 ``--allow-motion`` 下的
        ``/api/move`` 调用；``poll()`` 永远只写 ``get``。换算走 lamp_host.world。
        """
        vals = {"x": float(x), "y": float(y), "z": float(z_desk), "pitch": float(pitch)}
        bounds = pose_bounds()
        for key, value in vals.items():
            if not (bounds[key][0] <= value <= bounds[key][1]):
                raise ValueError(f"{key}={value} 超出安全范围 {list(bounds[key])}")
        ms = max(200, min(5000, int(ms)))
        h = desk_height()
        from lamp_host.world import to_firmware_z
        z_fw = to_firmware_z(vals["z"], h)
        cmd = (f"pose {vals['x']:.1f} {vals['y']:.1f} {z_fw:.1f} "
               f"{vals['pitch']:.1f} {ms}")
        if self._serial is None:
            return {"cmd": cmd, "reply": ["(演示模式：没有串口，未下发)"],
                    "sent": False, "w_pose": [vals["x"], vals["y"], z_fw, vals["pitch"]]}
        with self._lock:
            self._read_lines(0.01)
            self._serial.write((cmd + "\n").encode("ascii"))
            lines = self._read_lines(0.6)
        return {"cmd": cmd, "reply": lines, "sent": True,
                "w_pose": [vals["x"], vals["y"], z_fw, vals["pitch"]],
                "last_event": self.last_event}

    def close(self) -> None:
        with self._lock:
            if self._serial is not None:
                self._serial.close()
                self._serial = None


__all__ = ["ArmBridge", "parse_get", "parse_arrived", "simulated_state",
           "pose_bounds", "desk_height", "DEFAULT_BOUNDS"]
