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
from threading import Lock
import time
from dataclasses import dataclass, field
from typing import Callable, Protocol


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
            if not self._ensure():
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


class TcpTransport:
    """连 ESP32 的 8266 端口。构造即连接，失败直接抛——适合一次性脚本。"""

    def __init__(self, host: str, port: int = 8266, connect_timeout: float = 3.0):
        self.host, self.port = host, port
        self._sock = socket.create_connection((host, port), timeout=connect_timeout)
        self._sock.settimeout(0.05)
        self._buf = bytearray()

    def send_line(self, line: str) -> None:
        self._sock.sendall((line + "\n").encode("utf-8"))

    def read_line(self, timeout: float) -> str | None:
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
                    raise ConnectionError("peer closed")
                self._buf.extend(chunk)
            except socket.timeout:
                continue
        return None

    def close(self) -> None:
        try:
            self._sock.close()
        except OSError:
            pass


class ReconnectingTcpTransport:
    """断线自愈的 TCP 传输。运行时用这个，一次性脚本用上面的 TcpTransport。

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
            self._drop()                     # 半开连接：重连后补发一次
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
        light: out=60/50  target=60/50  breathing=off  module=present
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
                 cmd_timeout: float = 5.0, desk_height_cm: float = 0.0):
        """``desk_height_cm`` 是桌面系→固件系的竖直偏移 h（见 ``lamp_host.world``）。

        默认 0 表示调用方传入的已经是固件系坐标（旧行为）。runtime 会传实测值，
        上层（视觉、大模型、面板）因此只谈"桌面系"，灯头才不会整体低一个 h。
        """
        self._t = transport
        self._bounds = bounds or {}
        self.cmd_timeout = float(cmd_timeout)
        self.desk_height_cm = float(desk_height_cm)
        self._subs: list[Callable[[Event], None]] = []
        self.last_ok = False
        self._reply_lock = Lock()

    # ---------------- 内部 ----------------
    def _cmd(self, line: str, quiet: float = 0.15, timeout: float | None = None) -> list[str]:
        with self._reply_lock:
            return self._read_command_reply(line, quiet, timeout)

    def _read_command_reply(self, line: str, quiet: float, timeout: float | None) -> list[str]:
        """发一条命令，收齐应答。

        固件 0.4.0 起每条命令末尾回一行哨兵：成功 `OK <cmd>`，失败 `ERR <cmd>`。
        收到哨兵立刻返回，不再靠"静默 quiet 秒"猜——网络抖一次就会把半截应答
        当成完整结果，status 这种七行输出尤其危险。

        无哨兵时保留返回文本供诊断，命令状态保持失败。
        """
        self.last_ok = False
        command = line.split(maxsplit=1)[0]
        self._t.send_line(line)
        lines: list[str] = []
        deadline = time.monotonic() + (self.cmd_timeout if timeout is None else timeout)
        last = time.monotonic()
        while time.monotonic() < deadline:
            got = self._t.read_line(0.05)
            now = time.monotonic()
            if got is None:
                # 传输层已掉线：别傻等到超时，直接以失败收尾，面板和语音很快能恢复响应。
                if getattr(self._t, "connected", True) is False:
                    break
                if lines and now - last >= quiet:
                    break
                continue
            last = now
            if got.startswith("EVT "):
                parts = got.split()
                self._emit(Event(parts[1] if len(parts) > 1 else "unknown", parts[2:]))
                continue
            if got.startswith("OK ") or got.startswith("ERR "):
                if got in (f"OK {command}", f"ERR {command}"):
                    self.last_ok = got.startswith("OK ")
                    return lines
                continue
            lines.append(got)
        return lines

    def _check(self, axis: str, value: float) -> float:
        rng = self._bounds.get(axis)
        if rng and not (rng[0] <= value <= rng[1]):
            raise ValueError(f"{axis}={value} 超出安全范围 {rng}")
        return value

    def _emit(self, ev: Event) -> None:
        for cb in self._subs:
            try:
                cb(ev)
            except Exception:
                pass

    # ---------------- 下行 ----------------
    def pose(self, x: float, y: float, z: float, pitch: float, ms: int = 1500) -> list[str]:
        """``z`` 是**桌面系**高度（0 = 桌面）。

        越界检查也在桌面系做——``safety.pose_bounds`` 整块都用桌面系表达，
        这样"最低允许桌面下 2cm"这种话能直接写进配置，不用跟着 h 改。
        检查完再减 h 换成固件系下发；顺序反了会把桌面上所有点都判成越界。
        """
        self._check("x", x)
        self._check("y", y)
        self._check("z", z)
        self._check("pitch", pitch)
        z_fw = z - self.desk_height_cm
        return self._cmd(f"pose {x:.1f} {y:.1f} {z_fw:.1f} {pitch:.1f} {ms}")

    def joint(self, base: float, shoulder: float, elbow: float, wrist: float,
              ms: int = 1500) -> list[str]:
        return self._cmd(f"joint {base:.1f} {shoulder:.1f} {elbow:.1f} {wrist:.1f} {ms}")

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
        except Exception as exc:
            return False, f"舵机总线读取失败：{exc}"
        missing = [ln.strip() for ln in lines if "no-reply" in ln]
        if missing:
            return False, "舵机总线无回包（5 个舵机都/部分不应答，请检查舵机供电开关与总线插头）"
        return True, ""

    def light(self, brightness: int, cct: int) -> list[str]:
        b = max(0, min(100, int(brightness)))
        c = max(0, min(100, int(cct)))
        return self._cmd(f"light {b} {c}")

    def light_mode(self, mode: str, brightness: int) -> list[str]:
        if mode not in ("white", "warm", "night", "breath", "rainbow", "ocean", "warning", "sleep"):
            raise ValueError("未知灯效")
        if type(brightness) is not int or not 0 <= brightness <= 100:
            raise ValueError("亮度须在 0% 到 100% 之间")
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
        return self._cmd("stop", quiet=0.08, timeout=2.0)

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
            if time.monotonic() >= deadline:
                return

    def close(self) -> None:
        self._t.close()
