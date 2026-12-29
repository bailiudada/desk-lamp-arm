"""I2 调控接口：上位机 -> ESP32。

传输层是「一行一条命令」的文本协议，与固件 CommandService::handleText 对齐。
串口和 TCP 共用同一套语义，所以这里只依赖一个 Transport。

设计要点
--------
* 所有下行都过 _cmd()，上层不允许自己拼字符串（否则越界检查会被绕过）。
* pose() 在发出前按 safety.pose_bounds 校验，LLM 给错坐标直接拒绝。
* 事件行（EVT 开头）与命令应答混在同一个流里，_cmd() 负责分流。
"""
from __future__ import annotations

import socket
import re
from contextlib import contextmanager
from threading import Lock, local
import time
from dataclasses import dataclass, field, replace
from typing import Callable, Protocol

from ..aim import Aim, _limits, ik_error, illumination_fallback_limits, pose_ranges, validate_manual_pose
from ..shade import illumination_guard
from ..world import ArmGeometry
from .light import BRIGHTNESS_MAX, LEGACY_MAX, valid_light


class Transport(Protocol):
    def send_line(self, line: str) -> None: ...
    def read_line(self, timeout: float) -> str | None: ...
    def close(self) -> None: ...


class SerialTransport:
    """机械臂主控的 USB 串口使用与 TCP 相同的文本协议。

    和 ``ReconnectingTcpTransport`` 一样是断线自愈的：构造不打开端口，ESP32
    断电/重启/拔插导致 COM 口暂时打不开或读写出错时只记录断开，后台按退避
    自动重开，绝不把 SerialException 冒到主循环把整个运行时（含 Web 面板）带崩。
    """

    def __init__(self, port: str, backoff: list[float] | None = None):
        self.port = port
        self._backoff = list(backoff or [0.5, 1, 2, 3, 5])
        self._serial = None
        self._buf = bytearray()
        self._step = 0
        self._next_try = 0.0
        self._ever_connected = False
        self._closed = False

    @property
    def connected(self) -> bool:
        return self._serial is not None

    def _drop(self) -> None:
        if self._serial is not None:
            try:
                self._serial.close()
            except Exception:
                pass
            self._serial = None
        self._buf.clear()

    def _ensure(self) -> bool:
        if self._serial is not None:
            return True
        if self._closed:
            return False
        now = time.monotonic()
        if now < self._next_try:
            return False
        ser = None
        try:
            import serial

            ser = serial.Serial(port=None, baudrate=115200, timeout=0.03, write_timeout=0.2)
            # 先关 DTR/RTS 再设端口打开，尽量避免打开串口时把 ESP32 复位。
            ser.dtr = ser.rts = False
            ser.port = self.port
            ser.open()
        except Exception as exc:   # SerialException / PermissionError / FileNotFoundError
            if ser is not None:
                try:
                    ser.close()
                except Exception:
                    pass
            wait = self._backoff[min(self._step, len(self._backoff) - 1)]
            self._step += 1
            self._next_try = now + wait
            print(f"[link] 串口 {self.port} 暂时打不开（{type(exc).__name__}），{wait:g}s 后重试",
                  flush=True)
            return False
        self._serial = ser
        self._buf.clear()
        self._step = 0
        self._next_try = 0.0
        if self._ever_connected:
            print(f"[link] 串口已重连 {self.port}", flush=True)
        else:
            print(f"[link] 串口已连接 {self.port}", flush=True)
        self._ever_connected = True
        return True

    def send_line(self, line: str) -> None:
        if not self._ensure():
            raise ConnectionError(f"设备离线：串口 {self.port} 未连接")
        payload = (line + "\n").encode("utf-8")
        try:
            self._serial.write(payload)
        except Exception as exc:
            self._drop()
            if line.split()[0] in ("pose", "joint", "action", "home", "roll", "servo") or not self._ensure():
                raise ConnectionError(f"串口发送失败：{self.port}") from exc
            try:
                self._serial.write(payload)
            except Exception as exc2:
                self._drop()
                raise ConnectionError(f"串口发送失败：{self.port}") from exc2

    def read_line(self, timeout: float) -> str | None:
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            end = self._buf.find(b"\n")
            if end >= 0:
                line = bytes(self._buf[:end])
                del self._buf[:end + 1]
                return line.decode("utf-8", "replace").rstrip("\r")
            if self._serial is None:
                if not self._ensure():
                    remain = deadline - time.monotonic()
                    if remain > 0:
                        time.sleep(min(0.05, remain))
                    return None
            try:
                self._serial.timeout = min(0.03, max(0.0, deadline - time.monotonic()))
                self._buf.extend(self._serial.read(min(4096, self._serial.in_waiting or 1)))
            except Exception as exc:
                print(f"[link] 串口断开：{self.port}（{type(exc).__name__}），等待设备重新上电…",
                      flush=True)
                self._drop()
                self._next_try = 0.0
                return None
            if len(self._buf) > 8192:
                self._buf.clear()
        return None

    def close(self) -> None:
        self._closed = True
        self._drop()


class ReconnectingTcpTransport:
    """断线自愈的 TCP 传输。

    三个必须做对的地方
    ------------------
    * **构造不连接**：ESP32 还没上电时上位机也得能起来，面板照样打开、摄像头照样拉流，
      只是控制功能暂时不可用。构造函数里连不上就抛异常，等于把整条链路的启动顺序钉死了。
    * **指数退避**：1s → 2 → 4 → 8 → 10（封顶），由 ``settings.device.reconnect_backoff`` 给。
      不做退避的话，设备没上电时会每秒疯狂重连，把日志刷满。
    * **重连后重发一次**：半开连接（对端重启、NAT 超时）第一次 send 会失败，
      此时立刻重连并补发一次，用户感知不到。补发只做一次，避免命令被执行两遍。
    """

    def __init__(self, host: str, port: int = 8266, connect_timeout: float = 3.0,
                 backoff: list[float] | None = None):
        self.host, self.port = host, port
        self.connect_timeout = connect_timeout
        self._backoff = list(backoff or [1, 2, 4, 8, 10])
        self._sock: socket.socket | None = None
        self._buf = bytearray()
        self._step = 0
        self._next_try = 0.0
        self.ever_connected = False
        self.connect_allowed = None

    # ---------------- 连接管理 ----------------
    @property
    def connected(self) -> bool:
        return self._sock is not None

    def _drop(self) -> None:
        if self._sock is not None:
            try:
                self._sock.close()
            except OSError:
                pass
            self._sock = None
            self._buf.clear()

    def _ensure(self) -> bool:
        """尽力连上。连不上返回 False，并把下次尝试时间往后推。"""
        if self._sock is not None:
            return True
        now = time.monotonic()
        if now < self._next_try:
            return False
        if self.connect_allowed and not self.connect_allowed():
            self._next_try = now + 2
            return False
        try:
            sock = socket.create_connection((self.host, self.port),
                                            timeout=self.connect_timeout)
            sock.settimeout(0.05)
        except OSError as exc:
            wait = self._backoff[min(self._step, len(self._backoff) - 1)]
            self._step += 1
            self._next_try = now + wait
            print(f"[link] 连不上 {self.host}:{self.port}（{exc}），{wait:.0f}s 后重试")
            return False
        self._sock = sock
        self._buf.clear()
        self._step = 0
        self._next_try = 0.0
        if self.ever_connected:
            print(f"[link] 已重连 {self.host}:{self.port}")
        self.ever_connected = True
        return True

    # ---------------- Transport 协议 ----------------
    def send_line(self, line: str) -> None:
        if not self._ensure():
            raise ConnectionError(f"设备离线：{self.host}:{self.port}")
        try:
            self._sock.sendall((line + "\n").encode("utf-8"))
        except OSError:
            self._drop()
            if line.split()[0] in ("pose", "joint", "action", "home", "roll", "servo"):
                raise ConnectionError("发送中断，未重复下发运动指令")
            if not self._ensure():
                raise ConnectionError(f"发送失败且重连不成功：{line}")
            self._sock.sendall((line + "\n").encode("utf-8"))

    def read_line(self, timeout: float) -> str | None:
        if self._sock is None and not self._ensure():
            time.sleep(min(timeout, 0.05))
            return None
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            nl = self._buf.find(b"\n")
            if nl >= 0:
                raw = bytes(self._buf[:nl])
                del self._buf[: nl + 1]
                return raw.decode("utf-8", "replace").rstrip("\r")
            try:
                chunk = self._sock.recv(4096)
                if not chunk:
                    self._drop()
                    return None
                self._buf.extend(chunk)
            except socket.timeout:
                continue
            except OSError:
                self._drop()
                return None
        return None

    def close(self) -> None:
        self._drop()


@dataclass
class Event:
    name: str
    args: list[str] = field(default_factory=list)


@dataclass
class ArmState:
    """``status`` 命令的解析结果。字段缺失时保持默认值，不要抛异常。

    对应固件 textStatus() 的五段输出（固件 0.4.0）::

        ---- 状态 ----
        arm=IDLE  pose_known=yes  mode=idle  alert_count=0
        action=-  step=0  busy=no  plays=3
        light: out=60/50  target=60/50  breathing=off  module=present  bri_max=200
        net: STA 192.168.1.23
        cfg: L4=17.70cm  trim=(0.0, 0.0, 0.0, 0.0)  source=flash
    """

    mode: str = "idle"
    busy: bool = False
    x: float = 0.0
    y: float = 0.0
    z: float = 0.0
    pitch: float = 0.0
    light_bri: int = 0
    light_cct: int = 50
    # 下面这些是面板和上下文要用的，之前解析漏了
    arm: str = ""              # IDLE / MOVING / FAULT
    pose_known: bool = False   # 断电重启后为 no，需要 sync
    alert_count: int = 0
    action: str = ""           # 正在播的动作名，空表示没有
    light_module: str = ""     # present / NOT CONNECTED
    bri_max: int = LEGACY_MAX  # 旧主控不提供上限，超过 100 会被裁剪
    net: str = ""              # "STA 192.168.1.23" / "AP 192.168.4.1"
    l4: float = 0.0
    raw: str = ""


def _kv(text: str, key: str) -> str:
    """从 'arm=IDLE  mode=idle' 这种行里抠出某个键的值，抠不到返回空串。"""
    for token in text.replace(":", " ").split():
        if token.startswith(key + "="):
            return token.split("=", 1)[1]
    return ""


class DeviceLink:
    """下行命令的唯一入口。"""

    def __init__(self, transport: Transport, bounds: dict | None = None,
                 cmd_timeout: float = 5.0, desk_height_cm: float = 0.0,
                 geometry: ArmGeometry | None = None):
        """``desk_height_cm`` 是桌面系→固件系的竖直偏移 h（见 ``lamp_host.world``）。

        默认 0 表示调用方传入的已经是固件系坐标（旧行为）。runtime 会传实测值，
        上层（视觉、大模型、面板）因此只谈"桌面系"，灯头才不会整体低一个 h。
        """
        self._t = transport
        self.cmd_timeout = float(cmd_timeout)
        self.geometry = geometry or ArmGeometry(float(desk_height_cm))
        self._bounds = bounds or {}
        if self.geometry.shade:
            self._bounds = pose_ranges(self._bounds, self.geometry)
        self._subs: list[Callable[[Event], None]] = []
        self._reply = local()  # 面板轮询和语音在不同线程，状态查询不能覆盖运动回执。
        self.last_ok = False
        self._reply_lock = Lock()
        self._sequence_lock = Lock()
        self.motion_epoch = 0
        self._expected_breathe_abort = None

    @property
    def desk_height_cm(self):
        return self.geometry.h

    @desk_height_cm.setter
    def desk_height_cm(self, value):
        self.geometry = replace(self.geometry, h=float(value))

    @contextmanager
    def motion_sequence(self, epoch=None, *, timeout=8.0, active=None):
        """串行执行动作组，等待期间不占用通信锁，急停可随时插入。"""
        ticket = self.motion_epoch if epoch is None else epoch
        if not self._sequence_lock.acquire(timeout=timeout):
            raise TimeoutError("上一组动作仍在执行，本次请求已取消")
        try:
            self._reply.ticket = ticket
            self._reply.active = active
            self._reply.illumination_starts = None
            yield
        finally:
            del self._reply.illumination_starts
            del self._reply.active
            del self._reply.ticket
            self._sequence_lock.release()

    def _check_sequence(self):
        active = getattr(self._reply, "active", None)
        if active and not active():
            raise RuntimeError("跟踪已取消")
        if getattr(self._reply, "ticket", self.motion_epoch) != self.motion_epoch:
            raise RuntimeError("急停、故障或其他手动操作已中断动作队列")

    def _interrupt_breathe(self):
        # 在同一动作队列内交接，不调用会取消当前队列的外部急停接口。
        with self._reply_lock:
            self._check_sequence()
            self._expected_breathe_abort = self.motion_epoch
            self._read_command_reply("stop", timeout=2.0)
            self._check_sequence()
            if not self.last_ok:
                raise RuntimeError("主控未确认停止呼吸，已取消后续动作")

    def wait_idle(self, timeout=8.0, *, interrupt_breathe=False):
        if not interrupt_breathe or not hasattr(self._reply, "ticket"):
            return self._wait_idle(timeout, False)
        try:
            return self._wait_idle(timeout, True)
        finally:
            self._expected_breathe_abort = None

    def _wait_idle(self, timeout, interrupt_breathe):
        """home/pose 看 arm，关键帧间的停留还要看动作库 busy。"""
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            self._check_sequence()
            st = self.status()
            self._check_sequence()
            if not self.last_ok or st.arm not in ("MOVING", "IDLE") or not st.pose_known:
                raise RuntimeError(self.last_error or "未确认主控状态或机械臂位姿，已停止后续动作")
            if _kv(st.raw, "busy") not in ("yes", "no"):
                raise RuntimeError("动作状态不完整，已停止后续动作")
            if st.action == "breathe":
                if not interrupt_breathe:
                    raise RuntimeError("呼吸动作正在循环，请先停止")
                self._interrupt_breathe()
                interrupt_breathe = False
                # 固件在下一轮 tick 才发出中止事件，必须重新确认空闲。
                time.sleep(0.1)
                continue
            if st.arm == "IDLE" and not st.busy and not st.action:
                return
            time.sleep(0.1)
        raise TimeoutError("等待机械臂空闲超时，已取消后续动作")

    @property
    def last_ok(self):
        return getattr(self._reply, "ok", False)

    @last_ok.setter
    def last_ok(self, value):
        self._reply.ok = value

    @property
    def last_ack(self):
        return getattr(self._reply, "ack", "")

    @property
    def last_error(self):
        return getattr(self._reply, "error", "")

    # ---------------- 内部 ----------------
    def _cmd(self, line: str, timeout: float | None = None) -> list[str]:
        with self._reply_lock:
            self._reply.illumination_starts = None
            op = line.split()[0].lower()
            if op in ("light","lightmode","servo"):
                self._check_sequence()
            if op == "stop":
                self.motion_epoch += 1
            elif op in ("home", "action", "pose", "joint", "joints", "roll", "sync", "mode"):
                if hasattr(self._reply, "ticket"):
                    self._check_sequence()
                else:
                    self.motion_epoch += 1
            return self._read_command_reply(line, timeout)

    def _read_command_reply(self, line: str, timeout: float | None) -> list[str]:
        """发一条命令，收齐应答。

        固件 0.4.0 起每条命令末尾回一行哨兵：成功 `OK <cmd>`，失败 `ERR <cmd>`。
        收到哨兵立刻返回，不再靠"静默 quiet 秒"猜——网络抖一次就会把半截应答
        当成完整结果，status 这种七行输出尤其危险。

        无哨兵时保留返回文本供诊断，命令状态保持失败。
        """
        self.last_ok = False
        self._reply.error = ""
        self._reply.ack = ""
        command = line.split(maxsplit=1)[0]
        self._t.send_line(line)
        lines: list[str] = []
        deadline = time.monotonic() + (self.cmd_timeout if timeout is None else timeout)
        # 应答可能跨越多个 TCP 包；仅同名结束行可以确认命令。
        while time.monotonic() < deadline:
            got = self._t.read_line(0.05)
            if got is None:
                # 传输层已掉线：别傻等到超时，直接以失败收尾，面板和语音很快能恢复响应。
                if getattr(self._t, "connected", True) is False:
                    break
                if command != "stop" and hasattr(self._reply, "ticket"):
                    self._check_sequence()
                continue
            if got.startswith("EVT "):
                parts = got.split()
                if (command in ("pose", "joint", "home") and len(parts) >= 4
                        and parts[1] == "fault" and parts[2].isdigit()):
                    self._reply.error = parts[3]
                event = Event(parts[1] if len(parts) > 1 else "unknown", parts[2:])
                # 当前 pose 被几何限位拒绝时，本次目标未生效；让播放层在同一队列内重新规划。
                geometric = (command == "pose" and event.name == "fault"
                             and len(event.args) == 2 and event.args[0].isdigit()
                             and event.args[1] in ("OUT_OF_REACH", "LIMIT_VIOLATION", "TOO_CLOSE"))
                self._emit(event, pose_rejected=geometric)
                continue
            if got.startswith("OK ") or got.startswith("ERR "):
                if got in (f"OK {command}", f"ERR {command}"):
                    self._reply.ack = got
                    self.last_ok = got.startswith("OK ") and not self.last_error
                    if not self.last_ok and not self.last_error:
                        self._reply.error = got
                    return lines
                continue
            # 较老固件在 pose OUT_OF_REACH 后仍打印 OK pose。保留正文的错误。
            parts = got.split()
            if command == "action" and got.strip().startswith("err="):
                self._reply.error = got.strip()[4:]
            if (command in ("pose", "joint", "home") and len(parts) >= 2
                    and parts[0] == command and parts[1] not in ("OK", "ACCEPTED")):
                self._reply.error = parts[1]
            lines.append(got)
        reason = "连接断开" if getattr(self._t, "connected", True) is False else "等待确认超时"
        # 无序号协议不能把迟到的同名确认留给下一条命令。
        if isinstance(self._t, (ReconnectingTcpTransport, SerialTransport)):
            self._t.close()
        self._reply.error = f"{command} {reason}" + (f" ({self.last_error})" if self.last_error else "")
        return lines

    def _check(self, axis: str, value: float) -> float:
        rng = self._bounds.get(axis)
        if rng and not (rng[0] <= value <= rng[1]):
            raise ValueError(f"{axis}={value} 超出安全范围 {rng}")
        return value

    def _emit(self, ev: Event, *, pose_rejected=False) -> None:
        if ev.name == "fault" and not pose_rejected:
            if (self._expected_breathe_abort == self.motion_epoch
                    and ev.args == ["action", "breathe", "ABORTED"]):
                self._expected_breathe_abort = None
                ev = Event("arm.breathe_stopped", [])
            else:
                self.motion_epoch += 1
        for cb in self._subs:
            try:
                cb(ev)
            except Exception:
                pass

    # ---------------- 下行 ----------------
    def pose(self, x: float, y: float, z: float, pitch: float, ms: int = 1500) -> list[str]:
        """``z`` 是**桌面系**高度（0 = 桌面）。

        检查真实出光口的桌面系范围，再换算为固件 W 参考点。
        """
        self._check("x", x)
        self._check("y", y)
        self._check("z", z)
        self._check("pitch", pitch)
        wire = self.geometry.wire_pose((x, y, z, pitch))
        if self.geometry.eccentric:
            for key, value in zip(("x","y","z","pitch"), self.geometry.desk_pose(wire)):
                self._check(key, round(value, 1))
        return self._send_pose(wire, ms)

    def manual_pose(self, pose, ms: int = 1500) -> list[str]:
        """显式手动位姿。扩展高度仅在动作锁内、通过实测路径检查后使用。"""
        if not self.geometry.shade:
            return self.pose(*pose, ms=ms)
        if not hasattr(self._reply, "ticket"):
            raise RuntimeError("手动位姿需要在动作队列内执行")
        target = validate_manual_pose(pose, self._bounds, self.geometry)
        wire = self.geometry.wire_pose(target)
        actual = tuple(round(v, 1) for v in self.geometry.desk_pose(wire))
        validate_manual_pose(actual, self._bounds, self.geometry)
        self.check_pose_path(wire)
        return self._send_pose(wire, ms)

    def illuminate(self, aim: Aim, ms: int = 1500) -> list[str]:
        """仅给自动照射规划使用备用高度。原范围内走普通位姿入口。"""
        if not aim.height_fallback:
            if self.geometry.shade:
                self.check_pose_path(self.geometry.wire_pose(aim.pose), reuse_diag=True, automatic=True)
            return self.pose(*aim.pose, ms=ms)
        limits = illumination_fallback_limits(self.geometry, _limits(self._bounds, self.geometry))
        if not limits:
            raise ValueError("未启用照射备用高度")
        wire = self.geometry.wire_pose(aim.pose)
        actual = self.geometry.desk_pose(wire)
        for value, sent, (lo, hi) in zip(aim.pose, actual, limits):
            if not lo <= value <= hi or not lo <= round(sent, 1) <= hi:
                raise ValueError("照射位姿超出备用范围")
        if actual[2] > limits[2][1]:
            raise ValueError("协议换算后的光源高度超过备用上限")
        # 同一动作锁内，上一条命令的双起点仍可用于发出前复核，避免跟踪重复查总线。
        self.check_pose_path(wire, reuse_diag=True, automatic=True)
        return self._send_pose(wire, ms)

    def _send_pose(self, wire, ms):
        return self._cmd("pose " + " ".join(f"{v:.1f}" for v in wire) + f" {ms}")

    def joint(self, base: float, shoulder: float, elbow: float, wrist: float,
              ms: int = 1500) -> list[str]:
        return self._cmd(f"joint {base:.1f} {shoulder:.1f} {elbow:.1f} {wrist:.1f} {ms}")

    def read_focus(self) -> int:
        lines = self._cmd("servo")
        if self.last_ok:
            for line in lines:
                match = re.match(r"\s*servo\s+2\s*:\s*(\d+)\b", line)
                if match and 0 <= int(match[1]) <= 1000:
                    return int(match[1])
        raise RuntimeError("未读到 ID2 聚光位置")

    def preset_focus(self, target: int, move_ms: int) -> list[str]:
        from .focus import focus_command
        return self._cmd(focus_command(target, move_ms))

    def roll(self, deg: float, ms: int = 300) -> list[str]:
        return self._cmd(f"roll {deg:.1f} {ms}")

    def action(self, name: str) -> list[str]:
        return self._cmd(f"action {name}")

    def home(self, ms: int = 1500) -> list[str]:
        return self._cmd(f"home {ms}", timeout=3.0)

    def servo_bus_alive(self) -> tuple[bool, str]:
        """读一次舵机位置；全部/任一 no-reply 说明舵机供电或总线有问题。"""
        try:
            lines = self._cmd("ver", timeout=2.0)
            if not self.last_ok:
                return False, self.last_error or "主控未确认舵机检查"
        except Exception as exc:
            return False, f"舵机总线读取失败：{exc}"
        missing = [ln.strip() for ln in lines if "no-reply" in ln]
        if missing:
            return False, "舵机总线无回包（5 个舵机都/部分不应答，请检查舵机供电开关与总线插头）"
        return True, ""

    def check_pose_path(self, wire, *, reuse_diag=False, automatic=False):
        """在动作锁内复核手动或预设位姿，按最终的固件指令计算路径。"""
        from tools.arm_viewer.kinematics import WorldPose, inverse
        guard = illumination_guard(self.geometry) if automatic else self.geometry.shade
        if not guard:
            return
        result = inverse(WorldPose(*wire))
        if not result.ok:
            raise ValueError(ik_error(result))
        if not guard.destination_clear(result.joints, self.geometry):
            raise ValueError("目标位姿的灯罩离桌面或底座过近，未下发")
        starts = getattr(self._reply, "illumination_starts", None) if reuse_diag else None
        if not starts:
            starts = self.illumination_start()
        clear = (guard.illumination_path(starts, result.joints, self.geometry) if automatic
                 else all(guard.safe_path(j, result.joints, self.geometry) for j in starts))
        if not clear:
            raise ValueError("当前位姿到目标的灯罩路径间隙不足，未下发")

    def illumination_start(self):
        """同时读轨迹起点和编码器，避免把卡住的关节当作正常到位。"""
        starts = self._diagnostic_angles(moving=False)
        if hasattr(self._reply, "ticket"):
            self._reply.illumination_starts = starts
        return starts

    def motion_feedback(self):
        """动作中的只读观测。不能充当规划起点，也不写入任何起点缓存。"""
        return self._diagnostic_angles(moving=True)

    def _diagnostic_angles(self, *, moving):
        from tools.arm_viewer.kinematics import JointAngles, link4, within_limits
        lines = self._cmd("diag", timeout=.7 if moving else 2.0)
        header = next((s for s in lines if s.startswith("state=")), "")
        states = ("MOVING", "IDLE") if moving else ("IDLE",)
        if (not self.last_ok or _kv(header, "state") not in states
                or _kv(header, "pose_known") != "yes"):
            if moving:
                raise ValueError("运动中未确认关节状态")
            raise ValueError("主控未确认静止位姿，暂停运动")
        if float(_kv(header, "L4").removesuffix("cm") or 0) != link4():
            raise ValueError("主控与上位机的 L4 长度不同，暂停运动")
        angles = {}
        for line in lines:
            m = re.match(r"^\s*(base|shoulder|elbow|wrist)\s+(-?\d+(?:\.\d+)?)\s+(-?\d+(?:\.\d+)?)\s", line)
            if m:
                angles[m[1]] = (float(m[2]), float(m[3]))
        if len(angles) != 4:
            raise ValueError("缺少关节回读，无法检查灯罩路径")
        if any(abs(soft-real) > 5 for soft, real in angles.values()):
            raise ValueError("舵机偏差超过 5°，请检查是否卡住")
        starts = tuple(JointAngles(**{k: v[i] for k, v in angles.items()}) for i in (0, 1))
        if not all(within_limits(j)[0] for j in starts):
            raise ValueError("关节回读超出限位，请检查机械臂")
        return starts

    def require_brightness(self, brightness: int) -> None:
        if type(brightness) is not int or not 0 <= brightness <= BRIGHTNESS_MAX:
            raise ValueError(f"亮度必须是 0–{BRIGHTNESS_MAX} 的整数")
        if brightness > LEGACY_MAX:
            # 旧主控会把高值裁到 100 后仍返回 OK。重连后也重新核对，不能沿用上次设备的上限。
            st = self.status()
            if not self.last_ok:
                raise ConnectionError("未确认主控的亮度范围，未下发")
            if brightness > st.bri_max:
                raise ValueError("当前主控只支持 0–100，请先升级 C3 灯板，再升级机械臂主控")

    def light(self, brightness: int, cct: int) -> list[str]:
        if not valid_light(brightness, cct):
            raise ValueError("亮度应为 0–200、色温应为 0–100，均为整数")
        self.require_brightness(brightness)
        return self._cmd(f"light {brightness} {cct}")

    def light_mode(self, mode: str, brightness: int) -> list[str]:
        if mode not in ("white", "warm", "night", "breath", "rainbow", "ocean", "warning", "sleep"):
            raise ValueError("未知灯效")
        self.require_brightness(brightness)
        return self._cmd(f"lightmode {mode} {brightness}")

    def mode(self, name: str) -> list[str]:
        if name not in ("manual", "idle", "follow", "alert", "talk"):
            raise ValueError(f"未知模式 {name}")
        return self._cmd(f"mode {name}")

    def event(self, kind: str, x: float = 0.0, y: float = 0.0, z: float = 0.0) -> list[str]:
        if kind not in ("object", "lost", "hunch", "posture", "voice", "voiceend"):
            raise ValueError(f"未知事件 {kind}")
        return self._cmd(f"event {kind} {x:.1f} {y:.1f} {z:.1f}")

    def stop(self) -> list[str]:
        return self._cmd("stop", timeout=2.0)

    def sync(self) -> list[str]:
        return self._cmd("sync", timeout=8.0)

    def status(self) -> ArmState:
        lines = self._cmd("status")
        st = ArmState(raw="\n".join(lines))
        for ln in lines:
            if "mode=" in ln:
                st.mode = _kv(ln, "mode") or st.mode
                st.arm = _kv(ln, "arm") or st.arm
                st.pose_known = _kv(ln, "pose_known").lower() == "yes"
                try:
                    st.alert_count = int(_kv(ln, "alert_count") or 0)
                except ValueError:
                    pass
            elif "busy=" in ln:
                st.busy = _kv(ln, "busy").lower() == "yes"
                st.action = "" if _kv(ln, "action") == "-" else _kv(ln, "action")
            elif ln.startswith("light"):
                # 即使接入曾支持 255 的主控，仍按当前灯板的上限控制。
                if self.last_ok and _kv(ln, "bri_max") in (str(BRIGHTNESS_MAX), "255"):
                    st.bri_max = BRIGHTNESS_MAX
                # 面板滑块和上下文要看目标亮度；out 是渐变/呼吸中的瞬时值，
                # 拿 out 会看到滑块随呼吸来回抖。旧固件没有 target 时退回 out。
                out = _kv(ln, "target") or _kv(ln, "out")
                if "/" in out:
                    bri, cct = out.split("/", 1)
                    try:
                        st.light_bri, st.light_cct = int(bri), int(cct)
                    except ValueError:
                        pass
                st.light_module = _kv(ln, "module")
            elif ln.startswith("net"):
                st.net = ln.split(":", 1)[1].strip() if ":" in ln else ""
            elif ln.startswith("cfg"):
                try:
                    st.l4 = float(_kv(ln, "L4").replace("cm", "") or 0)
                except ValueError:
                    pass
        return st

    # ---------------- 上行 ----------------
    def subscribe(self, cb: Callable[[Event], None]) -> None:
        self._subs.append(cb)

    def poll(self, timeout: float = 0.0) -> None:
        """不主动下发时也要调这个，把 EVT 行消化掉。"""
        if not self._reply_lock.acquire(blocking=False):
            return
        try:
            self._poll_events(timeout)
        finally:
            self._reply_lock.release()

    def _poll_events(self, timeout: float) -> None:
        deadline = time.monotonic() + timeout
        while True:
            got = self._t.read_line(0.05)
            if got and got.startswith("EVT "):
                parts = got.split()
                self._emit(Event(parts[1] if len(parts) > 1 else "unknown", parts[2:]))
                if parts[1:2] == ["arm.arrived"]:
                    # 已到位时立即把通信锁让回运行时，下一条动作仍须确认空闲并回读。
                    return
            if time.monotonic() >= deadline:
                return

    def close(self) -> None:
        self._t.close()
