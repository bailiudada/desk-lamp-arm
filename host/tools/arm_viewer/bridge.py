"""面板状态桥：把 ESP32 主控的文本回执解析成查看器能用的状态字典。

``poll()`` 只发只读命令 ``get``，并被动收集 ``EVT``，**不会下发任何运动/灯光命令**。
运动接口只在显式允许时开放。默认模式开着查看器不会改变设备状态。

固件 ``get`` 实际返回：
    state=IDLE  pose=(15.0, 0.0, 3.0)cm  pitch=-49.0
       base=0.0  shoulder=115.7  elbow=-88.5  wrist=-76.2  ik=OK
    OK get
"""
from __future__ import annotations

import re
from contextlib import contextmanager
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
        "source": "shared",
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


class PreviewBridge:
    """离线时只提供姿态预览，不持有设备连接。"""
    connected = False

    def poll(self, wait_s=0.35):
        return simulated_state()

    def head_state(self):
        raise RuntimeError("离线模拟无法回读舵机")


class SharedBridge:
    """所有 3D 动作均通过主面板的 DeviceLink 执行。"""
    def __init__(self, panel):
        self.on_disconnect = None
        self.last_event = None
        self.panel = panel
        self.link = panel.link
        self._worker = threading.local()
        self.link.subscribe(self._event)

    def _event(self, ev):
        if ev.name == "arm.arrived":
            self.last_event = parse_arrived("EVT arm.arrived " + " ".join(ev.args))

    @property
    def connected(self):
        return bool(self.panel.cache.snapshot().get("online")
                    and getattr(self.link._t, "connected", True))

    def poll(self, wait_s=0.35):
        if self.connected:
            try:
                lines = self.link._cmd("get")
                state = parse_get("\n".join(lines))
                if self.link.last_ok and state:
                    return dict(state, last_event=self.last_event)
            except OSError:
                pass
        if self.on_disconnect:
            self.on_disconnect()
        return dict(source="shared", connected=False, state="RECONNECTING",
                    pose=None, joints=None, ik="NO_REPLY", ts=time.time())

    @contextmanager
    def playback(self, cancel=None):
        """一整套预设占用一次队列。手动下发不排队，急停不等待此锁。"""
        if getattr(self._worker, "owned", False):
            self.link._check_sequence()
            yield
            return
        rt = self.panel.rt
        if not rt._utter_lock.acquire(False):
            raise RuntimeError("语音或展示正在执行，请稍后操作")
        try:
            if not self.connected:
                raise ConnectionError("主控未连接")
            def active():
                return not rt._stop.is_set() and not (cancel and cancel.is_set())
            with self.link.motion_sequence(timeout=0, active=active):
                self.link.wait_idle(interrupt_breathe=True)
                ready, reason = rt._arm_bus_ready()
                if not ready:
                    raise RuntimeError(reason or "舵机总线不可用")
                self.link._check_sequence()
                self._worker.owned = True
                try:
                    yield
                finally:
                    self._worker.owned = False
        finally:
            rt._utter_lock.release()

    def wait_for_step(self, cancel, duration):
        # 手机或主面板急停会更新 motion_epoch，长停留也需要及时释放动作锁。
        until = time.monotonic() + duration
        while not cancel.wait(max(0, min(.06, until - time.monotonic()))):
            self.link._check_sequence()
            if time.monotonic() >= until:
                return

    def _motion_reply(self, cmd, timeout):
        with self.playback():
            lines = self.link._cmd(cmd, timeout=max(timeout, 2.0))
            ack = self.link.last_ack
            self.panel.hub.log("3D", f"{cmd} · {ack or self.link.last_error}",
                               level="info" if self.link.last_ok else "warn")
            if not ack:
                raise ConnectionError(self.link.last_error or "主控未确认")
            if not self.link.last_ok and ack.startswith("OK"):
                raise RuntimeError(self.link.last_error or "主控拒绝动作")
            return [*lines, ack]

    def move_joint(self, name, angle, ms=0):
        with self.playback():
            return self._move_joint(name, angle, ms)

    def _query(self, name):
        if not self.connected:
            raise ConnectionError("主控未连接")
        lines = self.link._cmd(name)
        if not self.link.last_ok:
            raise RuntimeError(self.link.last_error or "未确认 " + name)
        return "\n".join(lines)

    def set_light(self, brightness, cct):
        with self.playback():
            self._query(f"light {brightness} {cct}")

    def preset_focus(self, target, move_ms):
        with self.playback():
            from lamp_host.link.focus import focus_command
            self._query(focus_command(target, move_ms))

    def stop(self):
        self.panel.rt.tracking.stop()
        lines = self.link.stop()
        if not self.link.last_ok:
            raise RuntimeError(self.link.last_error or "主控未确认急停")
        return dict(cmd="stop", reply=lines, sent=True)

    def move_to(self, x: float, y: float, z_desk: float, pitch: float,
                ms: int = 1500) -> dict[str, Any]:
        """显式下发一次 ``pose``：``z_desk`` 是桌面系 D，越界检查也在 D 系做。

        在桌面系做限位检查，再用 lamp_host.world 换算固件坐标。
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
        if not self.connected:
            return {"cmd": cmd, "reply": ["(演示模式：没有串口/TCP，未下发)"],
                    "sent": False, "w_pose": [vals["x"], vals["y"], z_fw, vals["pitch"]]}
        lines = self._motion_reply(cmd, 2.0)
        if not any(line in ("OK pose", "ERR pose") for line in lines):
            raise ConnectionError("未确认落点，已中止播放")
        return {"cmd": cmd, "reply": lines, "sent": True,
                "w_pose": [vals["x"], vals["y"], z_fw, vals["pitch"]],
                "last_event": self.last_event}

    def _move_joint(self, name: str, angle: float, ms: int = 0) -> dict[str, Any]:
        """只改一个关节角，其余三轴保持当前回读值，下发 ``joint B S E W``。

        用于调试腕俯仰（ID3）这类单轴：固件 ``joint`` 一次要四个角，这里先 poll
        当前姿态补齐另外三轴，避免把其它关节清零。校验用固件关节硬限位。
        """
        joints = FIRMWARE_JOINT_LIMITS
        if name not in joints:
            raise ValueError(f"未知关节 {name}，可选 {list(joints)}")
        angle = float(angle)
        lo, hi = joints[name]
        if not (lo <= angle <= hi):
            raise ValueError(f"{name}={angle} 超出关节限位 [{lo},{hi}]")

        state = self.poll(0.2)
        if self.connected and state.get("state") != "IDLE":
            return {"error": "未确认机械臂空闲", "sent": False}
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
        if not self.connected:
            return {"cmd": cmd, "reply": ["(演示模式：没有串口/TCP，未下发)"],
                    "sent": False, "joints": target}
        lines = self._motion_reply(cmd, 0.6)
        if "OK joint" not in lines:
            return {"cmd": cmd, "reply": lines, "sent": False, "joints": target,
                    "error": "主控未确认 joint，请先回读再操作 " + " ".join(lines)}
        return {"cmd": cmd, "reply": lines, "sent": True, "joints": target,
                "last_event": self.last_event}

    def head_state(self):
        # diag 的实测列已应用固件方向和零偏。ID2 在 roll 映射范围外也需保留原始读数。
        raw = re.search(r"servo\s+2\s*:\s*(\d+)", self._query("servo"))
        wrist = re.search(r"(?m)^\s*wrist\s+[-.\d]+\s+([-.\d]+)", self._query("diag"))
        return {"focus": int(raw[1]) if raw else None,
                "wrist": float(wrist[1]) if wrist else None}

    def set_focus(self, target):
        if type(target) is not int or not 0 <= target <= 800:
            raise ValueError("ID2 目标位置必须是 0–800 的整数")
        with self.playback():
            if self.poll().get("state") != "IDLE" or not self.connected:
                raise RuntimeError("未确认机械臂空闲")
            current = self.head_state()["focus"]
            if current is None or not 0 <= current <= 1000:
                raise RuntimeError("ID2 回读异常，未下发")
            duration = max(500, abs(target - current) * 2)
            self.preset_focus(target, duration)
            time.sleep(duration / 1000 + 0.15)
            actual = self.head_state()["focus"]
            self.panel.rt.tracking.manual_focus()
            return {"target": target, "actual": actual, "before": current}
