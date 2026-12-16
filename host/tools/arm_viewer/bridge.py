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


# 坐标安全边界（桌面系 D，cm / 度）——固定值，运行期不可改，面板只读展示。
# 取值 = 固件关节硬限位下的逆运动学可达范围（向盒内取整），与 settings.yaml 的
# safety.pose_bounds 一致：
#   x_max = y_max = L2+L3+L4 = 37.03（base=0 / ±90，z≈14.9 时水平伸直）
#   z_D max = h + L1+L2+L3 = 34.22（肩 90、肘 0、腕 -90，pitch=0）
#   pitch 在 z_D ≥ 10 下最小 -77.3°（再小够不到桌面以上 10cm，IK 必无解）
#   x 下限取 0：base±90 → x≥0；x<7.3 的细条在 y 较大时仍可达，不能切掉
# z 下限 10 是人为的桌面保护值，不取可达最小值。
DEFAULT_BOUNDS: dict[str, tuple[float, float]] = {
    "x": (0.0, 37.0), "y": (-37.0, 37.0),
    "z": (10.0, 34.2), "pitch": (-77.3, 0.0),
}

# 关节硬限位，与固件 Kinematics.h withinLimits 一致，固定不可改。
FIRMWARE_JOINT_LIMITS: dict[str, tuple[float, float]] = {
    "base": (-90.0, 90.0), "shoulder": (0.0, 180.0),
    "elbow": (-90.0, 90.0), "wrist": (-90.0, 90.0),
}


def limits_state() -> dict[str, Any]:
    return {
        "bounds": {k: list(v) for k, v in pose_bounds().items()},
        "joints": {k: list(v) for k, v in FIRMWARE_JOINT_LIMITS.items()},
    }


def pose_bounds() -> dict[str, tuple[float, float]]:
    """从配置读安全边界；失败时回落常量，绝不因为配置文件坏了就放开限制。
    配置只能比固定上限更紧（取交集），不能放宽。"""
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
        ms = int(ms)
        # 0 = 不写 TIME_MS，固件按 vmax/amax 自动规划梯形曲线（起停平滑）；
        # 非 0 时才夹到安全区间。写死时长会让 accel_ratio=0 退化成线性。
        ms = 0 if ms == 0 else max(200, min(5000, ms))
        h = desk_height()
        from lamp_host.world import to_firmware_z
        z_fw = to_firmware_z(vals["z"], h)
        cmd = (f"pose {vals['x']:.1f} {vals['y']:.1f} {z_fw:.1f} "
               f"{vals['pitch']:.1f}" + ("" if ms == 0 else f" {ms}"))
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

    def move_joint(self, name: str, angle: float, ms: int = 0) -> dict[str, Any]:
        """只改一个关节角，其余三轴保持当前回读值，下发 ``joint B S E W``。

        用于调试腕俯仰（ID3）这类单轴：固件 ``joint`` 一次要四个角，这里先 poll
        当前姿态补齐另外三轴，避免把其它关节清零。校验用固件关节硬限位。
        与 move_to 一样，只有 ``--allow-motion`` 下的 ``/api/joint`` 会调用。
        """
        joints = FIRMWARE_JOINT_LIMITS
        if name not in joints:
            raise ValueError(f"未知关节 {name}，可选 {list(joints)}")
        angle = float(angle)
        lo, hi = joints[name]
        if not (lo <= angle <= hi):
            raise ValueError(f"{name}={angle} 超出关节限位 [{lo},{hi}]")

        state = self.poll(0.2)
        cur = state.get("joints")
        if cur is None:
            return {"error": "读不到当前关节角，拒绝下发（避免把其它轴清零）", "sent": False}

        target = {k: float(cur[k]) for k in ("base", "shoulder", "elbow", "wrist")}
        target[name] = angle
        # 二次校验：当前姿态若已越界（放宽限位前的旧值），不能整段照发
        for k, value in target.items():
            klo, khi = joints[k]
            if not (klo <= value <= khi):
                raise ValueError(f"当前 {k}={value} 已超出限位 [{klo},{khi}]，请先回零")

        ms = 0 if int(ms) == 0 else max(200, min(5000, int(ms)))
        cmd = ("joint " + " ".join(f"{target[k]:.1f}"
               for k in ("base", "shoulder", "elbow", "wrist"))
               + ("" if ms == 0 else f" {ms}"))
        if self._serial is None:
            return {"cmd": cmd, "reply": ["(演示模式：没有串口，未下发)"],
                    "sent": False, "joints": target}
        with self._lock:
            self._read_lines(0.01)
            self._serial.write((cmd + "\n").encode("ascii"))
            lines = self._read_lines(0.6)
        return {"cmd": cmd, "reply": lines, "sent": True, "joints": target,
                "last_event": self.last_event}

    def close(self) -> None:
        with self._lock:
            if self._serial is not None:
                self._serial.close()
                self._serial = None


__all__ = ["ArmBridge", "parse_get", "parse_arrived", "simulated_state",
           "pose_bounds", "desk_height", "DEFAULT_BOUNDS", "FIRMWARE_JOINT_LIMITS",
           "limits_state"]
