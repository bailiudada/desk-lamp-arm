"""PC 端总启动入口：环境自检、主控发现、一键拉起整套服务。

用法（在 host 目录）：

    python -X utf8 -m lamp_host.launcher            # 交互菜单（双击 启动台灯.cmd）
    python -X utf8 -m lamp_host.launcher full       # Web 面板 + 运行时 + 视觉
    python -X utf8 -m lamp_host.launcher voice      # 语音联调（voice_demo）
    python -X utf8 -m lamp_host.launcher viewer     # 3D 调试台
    python -X utf8 -m lamp_host.launcher check      # 只做环境自检

这里只负责「发现设备 → 拼命令行 → 起子进程 → 看住进程」，业务全在
runtime / voice_demo / vision.demo / tools.arm_viewer 里，不重复实现。
"""
from __future__ import annotations

import argparse
import importlib.util
import os
import socket
import subprocess
import sys
import time
import webbrowser
from dataclasses import dataclass
from pathlib import Path
from typing import Sequence

from .config import settings

HOST_DIR = Path(__file__).resolve().parents[1]   # <仓库>/host
RUNTIME_MODULE = "lamp_host.runtime"
VISION_MODULE = "lamp_host.vision.demo"
VOICE_MODULE = "lamp_host.voice_demo"
VIEWER_MODULE = "tools.arm_viewer"


class LaunchError(RuntimeError):
    """启动条件不满足，给用户一句能看懂的话。"""


@dataclass(frozen=True)
class Device:
    kind: str      # "serial" | "wifi"
    target: str    # "COM10" | "192.168.1.23:8266"
    detail: str = ""

    def describe(self) -> str:
        where = "USB 串口" if self.kind == "serial" else "WiFi TCP"
        extra = f"（{self.detail}）" if self.detail else ""
        return f"{where} {self.target}{extra}"


# ---------------------------------------------------------------- 应答识别
def classify_reply(text: str) -> str:
    """把 `ver` 的应答分类成主控 / 灯板 / 其他。只读判断，不执行任何动作。"""
    if "LampArm" in text:
        return "main"
    for line in text.splitlines():
        if line.strip().startswith("LAMP"):
            return "lamp"
    return "unknown"


def _probe_tcp(host: str, port: int, timeout: float = 1.2) -> str:
    try:
        with socket.create_connection((host, port), timeout=timeout) as sock:
            sock.settimeout(0.2)
            sock.sendall(b"ver\n")
            chunks: list[bytes] = []
            deadline = time.monotonic() + timeout
            while time.monotonic() < deadline:
                try:
                    data = sock.recv(4096)
                except socket.timeout:
                    continue
                if not data:
                    break
                chunks.append(data)
                if b"LampArm" in b"".join(chunks) or b"OK ver" in b"".join(chunks):
                    break
            return classify_reply(b"".join(chunks).decode("utf-8", "replace"))
    except OSError:
        return "down"


def _probe_serial(port: str, timeout: float = 1.6) -> str:
    try:
        import serial
    except ImportError:
        return "no-serial-lib"
    ser = None
    try:
        ser = serial.Serial(port=None, baudrate=115200, timeout=0.05, write_timeout=0.2)
        ser.dtr = ser.rts = False
        ser.port = port
        ser.open()
        time.sleep(0.25)
        ser.reset_input_buffer()
        ser.write(b"ver\n")
        chunks: list[bytes] = []
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            data = ser.read(4096)
            if data:
                chunks.append(data)
                if b"LampArm" in b"".join(chunks):
                    break
        return classify_reply(b"".join(chunks).decode("utf-8", "replace"))
    except (OSError, Exception) as exc:   # serial.SerialException 也继承 OSError
        name = type(exc).__name__
        if name == "SerialException":
            return "busy-or-gone"
        return "error"
    finally:
        if ser is not None:
            try:
                ser.close()
            except Exception:
                pass


def list_serial_ports() -> list[str]:
    try:
        from serial.tools import list_ports
    except ImportError:
        return []
    try:
        return sorted(p.device for p in list_ports.comports() if not p.hwid.startswith("BTHENUM"))
    except Exception:
        return []


# ---------------------------------------------------------------- 设备发现
def discover_device(cfg: dict, notes: list[str] | None = None) -> Device | None:
    """先试配置里的 WiFi TCP，再逐个探测串口，找到第一个机械臂主控。

    `notes` 用来带出诊断信息（灯板串口、无响应等），方便 check 和启动时打印。
    """
    log = notes if notes is not None else []
    dev = cfg.get("device", {}) or {}
    host, port = dev.get("host", "192.168.1.23"), int(dev.get("port", 8266))
    kind = _probe_tcp(host, port)
    if kind == "main":
        return Device("wifi", f"{host}:{port}", "已应答 ver")
    log.append(f"WiFi {host}:{port} " + ("无响应" if kind == "down" else
                                          "已连上但无 LampArm 应答" if kind == "unknown" else f"应答={kind}"))

    ports = list_serial_ports()
    preferred = dev.get("serial_port")
    ordered = ([preferred] if preferred and preferred in ports else []) + [p for p in ports if p != preferred]
    if not ordered:
        log.append("没有发现可用串口")
        return None
    for name in ordered:
        kind = _probe_serial(name)
        if kind == "main":
            return Device("serial", name, "LampArm 已应答 ver")
        if kind == "lamp":
            log.append(f"{name}: ESP32-C3 灯板（不是主控）")
        elif kind == "busy-or-gone":
            log.append(f"{name}: 被占用或已断开")
        else:
            log.append(f"{name}: 无 LampArm 应答")
    return None


# ---------------------------------------------------------------- 命令拼装
def _python_prefix(python: str) -> list[str]:
    return [python, "-X", "utf8"]


def build_runtime_cmd(python: str, *, real_brain: bool = True, device: Device | None = None,
                      offline: bool = False, no_panel: bool = False,
                      no_voice: bool = False) -> list[str]:
    cmd = _python_prefix(python) + ["-m", RUNTIME_MODULE]
    if real_brain:
        cmd.append("--real-brain")
    if offline:
        cmd.append("--offline")
    elif device is not None and device.kind == "serial":
        cmd += ["--serial", device.target]
    elif device is not None and device.kind == "wifi":
        cmd.append("--wifi")
    if no_panel:
        cmd.append("--no-panel")
    if no_voice:
        cmd.append("--no-voice")
    return cmd


def build_vision_cmd(python: str, *, camera: str = "astra", state: str = "runs/state.json",
                     no_window: bool = True) -> list[str]:
    cmd = _python_prefix(python) + ["-m", VISION_MODULE, "--camera", camera, "--state", state]
    if no_window:
        cmd.append("--no-window")
    return cmd


def build_voice_cmd(python: str, *, device: Device | None = None, count: int = 20,
                    enable_motion: bool = False, offline: bool = False,
                    offline_voice: bool = False, say: str | None = None) -> list[str]:
    cmd = _python_prefix(python) + ["-m", VOICE_MODULE]
    if say is not None:
        cmd += ["--say", say]
    else:
        cmd += ["--count", str(count)]
    if offline:
        cmd.append("--offline")
    if offline_voice:
        cmd.append("--offline-voice")
    if enable_motion:
        cmd.append("--enable-motion")
    # 串口要显式传；WiFi 不传 --arm-port，voice_demo 会按 settings 走 TCP。
    if device is not None and device.kind == "serial":
        cmd += ["--arm-port", device.target]
    return cmd


def build_viewer_cmd(python: str, *, port: str | None = None, allow_motion: bool = False) -> list[str]:
    cmd = _python_prefix(python) + ["-m", VIEWER_MODULE]
    if port:
        cmd += ["--port", port]
    if allow_motion:
        cmd.append("--allow-motion")
    return cmd


# ---------------------------------------------------------------- 进程管理
def _terminate(proc: subprocess.Popen) -> None:
    if proc.poll() is not None:
        return
    proc.terminate()
    try:
        proc.wait(timeout=4)
    except subprocess.TimeoutExpired:
        proc.kill()
        proc.wait(timeout=2)


def _panel_address(cfg: dict) -> tuple[str, int]:
    panel = cfg.get("panel", {}) or {}
    host = str(panel.get("host", "127.0.0.1"))
    if host in ("0.0.0.0", "::", ""):
        host = "127.0.0.1"
    return host, int(panel.get("port", 8080))


def _port_open(host: str, port: int) -> bool:
    try:
        with socket.create_connection((host, port), timeout=0.3):
            return True
    except OSError:
        return False


def _wait_port(host: str, port: int, timeout: float, runtime: subprocess.Popen | None = None) -> bool:
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if runtime is not None and runtime.poll() is not None:
            return False
        if _port_open(host, port):
            return True
        time.sleep(0.25)
    return False


def _print_plan(title: str, lines: Sequence[str]) -> None:
    print(f"\n== {title} ==")
    for line in lines:
        print("  " + line)
    print(flush=True)


# ---------------------------------------------------------------- 各模式
def run_check(cfg_path: str | None = None) -> int:
    cfg = settings.load(cfg_path)
    print("== 环境自检 ==")
    print(f"  Python : {sys.executable} ({sys.version.split()[0]})")
    print(f"  host   : {HOST_DIR}")
    try:
        from .voice.paraformer import local_key
        key_ok = bool(local_key())
    except Exception:
        key_ok = False
    print(f"  百炼 key: {'已配置（DPAPI 可读）' if key_ok else '未配置 → 大模型/听写会降级'}")

    print(f"  主线语音 : 百炼流式 Paraformer + CosyVoice/Windows"
          f"（{'已有 key，麦克风可用则自动开启' if key_ok else '缺百炼 key → 语音自动关闭'}）")

    for label, module in (("fastapi/uvicorn", "fastapi"), ("opencv", "cv2"),
                          ("ultralytics", "ultralytics"), ("pyserial", "serial")):
        print(f"  依赖 {label:<14}: {'有' if importlib.util.find_spec(module) else '缺'}")

    ports = list_serial_ports()
    print(f"  串口   : {', '.join(ports) if ports else '无'}")
    notes: list[str] = []
    device = discover_device(cfg, notes)
    for note in notes:
        print(f"    - {note}")
    print(f"  主控   : {device.describe() if device else '未发现（可插 USB 或先配好 WiFi）'}")

    host, port = _panel_address(cfg)
    print(f"  面板   : {host}:{port} " + ("（已被占用/已在运行）" if _port_open(host, port) else "（空闲）"))
    print(f"  3D调试台: 127.0.0.1:8765 " + ("（已被占用/已在运行）" if _port_open("127.0.0.1", 8765) else "（空闲）"))
    return 0


def run_full(cfg_path: str | None = None, *, offline: bool = False, no_vision: bool = False,
             no_browser: bool = False, serial: str | None = None, wifi: bool = False,
             camera: str = "astra", no_voice: bool = False) -> int:
    cfg = settings.load(cfg_path)
    notes: list[str] = []
    if offline:
        device = None
    elif serial:
        device = Device("serial", serial, "手动指定")
    elif wifi:
        dev = cfg.get("device", {}) or {}
        device = Device("wifi", f"{dev.get('host', '192.168.1.23')}:{dev.get('port', 8266)}", "手动指定")
    else:
        device = discover_device(cfg, notes)
        if device is None:
            dev = cfg.get("device", {}) or {}
            target = f"{dev.get('host', '192.168.1.23')}:{dev.get('port', 8266)}"
            print("[launch] 未发现机械臂主控：先用 WiFi 配置启动，运行时会自动重连。")
            for note in notes:
                print(f"         - {note}")
            device = Device("wifi", target, "配置值，等待重连")

    python = sys.executable
    runtime_cmd = build_runtime_cmd(python, real_brain=True, device=device, offline=offline,
                                    no_voice=no_voice)
    vision_cmd = None if no_vision else build_vision_cmd(python, camera=camera)
    lines = [f"设备   : {device.describe() if device else '离线（不连设备）'}",
             f"运行时 : {' '.join(runtime_cmd[3:])}"]
    if vision_cmd:
        lines.append(f"视觉   : {' '.join(vision_cmd[3:])}")
    _print_plan("启动整套服务", lines)

    runtime = None
    vision = None

    def _spawn_runtime() -> subprocess.Popen:
        env = dict(os.environ)
        env["PYTHONUNBUFFERED"] = "1"   # 日志重定向时也实时落盘，方便排查
        return subprocess.Popen(runtime_cmd, cwd=str(HOST_DIR), env=env)

    try:
        runtime = _spawn_runtime()
        runtime_started_at = time.monotonic()
        host, port = _panel_address(cfg)
        panel_ready = _wait_port(host, port, timeout=25.0, runtime=runtime)
        if runtime.poll() is not None:
            print(f"[launch] 运行时提前退出（code={runtime.returncode}）")
            return runtime.returncode or 1

        if vision_cmd:
            vision = subprocess.Popen(vision_cmd, cwd=str(HOST_DIR))
            time.sleep(1.0)
            if vision.poll() is not None:
                print(f"[launch] 视觉进程启动后退出（code={vision.returncode}），面板继续运行；"
                      f"请检查相机/依赖，或用 --no-vision 跳过。")
                vision = None

        url = f"http://{host}:{port}/"
        if panel_ready:
            print(f"[launch] Web 面板已就绪：{url}")
            if not no_browser:
                try:
                    webbrowser.open(url)
                except Exception:
                    pass
        else:
            print(f"[launch] 面板端口 {host}:{port} 未在 25 秒内就绪，请看上面的 [panel] 日志。")
        print("[launch] 全部服务运行中，按 Ctrl+C 停止。", flush=True)

        warned_vision = False
        restart_delay = 1.0
        while True:
            rc = runtime.poll()
            if rc is not None:
                # 运行时（同时承载 Web 面板）崩溃时自动拉起：单次异常退出不能把面板永久打死。
                uptime = time.monotonic() - runtime_started_at
                if uptime < 8.0:
                    delay = restart_delay
                    restart_delay = min(restart_delay * 2, 10.0)
                else:
                    delay = 1.0
                    restart_delay = 2.0
                print(f"[launch] 运行时已退出（code={rc}），{delay:g} 秒后自动重启…", flush=True)
                time.sleep(delay)
                runtime = _spawn_runtime()
                runtime_started_at = time.monotonic()
                if _wait_port(host, port, timeout=25.0, runtime=runtime):
                    print(f"[launch] 运行时与面板已恢复：{url}", flush=True)
                else:
                    print("[launch] 重启后面板暂未就绪，继续守护重试…", flush=True)
                continue
            if vision is not None and vision.poll() is not None and not warned_vision:
                warned_vision = True
                print(f"[launch] 视觉进程已退出（code={vision.returncode}），其余服务继续运行。")
            time.sleep(0.5)
    except KeyboardInterrupt:
        print("\n[launch] 正在停止…")
        return 0
    finally:
        if vision is not None:
            _terminate(vision)
        if runtime is not None:
            _terminate(runtime)


def _resolve_voice_device(cfg: dict, serial: str | None, wifi: bool) -> Device | None:
    if serial:
        return Device("serial", serial, "手动指定")
    if wifi:
        dev = cfg.get("device", {}) or {}
        return Device("wifi", f"{dev.get('host', '192.168.1.23')}:{dev.get('port', 8266)}", "手动指定")
    return discover_device(cfg)


def run_voice(cfg_path: str | None = None, *, serial: str | None = None, wifi: bool = False,
              count: int = 20, enable_motion: bool = False, offline: bool = False,
              offline_voice: bool = False, say: str | None = None, yes: bool = False) -> int:
    cfg = settings.load(cfg_path)
    device = _resolve_voice_device(cfg, serial, wifi)
    if device is None:
        raise LaunchError("未找到机械臂主控：插好 USB 串口，或确认主控已连上 WiFi 后再试。")
    if offline_voice and device.kind != "serial":
        raise LaunchError("--offline-voice 只能走 USB 串口：请传 --serial COMx。")
    if enable_motion and not yes and sys.stdin.isatty():
        answer = input("确认机械臂周围已清空、限位可靠，允许本轮运动？[y/N] ").strip().lower()
        if answer not in ("y", "yes"):
            print("已取消。")
            return 1
    cmd = build_voice_cmd(sys.executable, device=device, count=count, enable_motion=enable_motion,
                          offline=offline, offline_voice=offline_voice, say=say)
    _print_plan("语音联调", [f"设备   : {device.describe()}", f"命令   : {' '.join(cmd[3:])}"])
    return subprocess.call(cmd, cwd=str(HOST_DIR))


def run_viewer(*, port: str | None = None, allow_motion: bool = False) -> int:
    cfg = settings.load()
    if not port:
        device = discover_device(cfg)
        if device is None or device.kind != "serial":
            raise LaunchError("3D 调试台目前只支持 USB 串口：请插好主控并传 --port COMx。")
        port = device.target
    cmd = build_viewer_cmd(sys.executable, port=port, allow_motion=allow_motion)
    _print_plan("3D 调试台", [f"串口   : {port}", f"命令   : {' '.join(cmd[3:])}"])
    return subprocess.call(cmd, cwd=str(HOST_DIR))


# ---------------------------------------------------------------- 交互菜单
MENU = """\
机械臂台灯 · PC 启动台
  1. 启动整套服务（Web 面板 + 大模型 + 视觉 + 语音）
  2. 语音联调（麦克风，20 轮，不运动）
  3. 语音联调（麦克风，20 轮，允许机械臂运动）
  4. 3D 调试台（只读）
  5. 3D 调试台（允许动作）
  6. 环境自检
  0. 退出
"""


def interactive_menu(cfg_path: str | None = None) -> int:
    while True:
        print("\n" + MENU)
        try:
            choice = input("选择: ").strip()
        except (EOFError, KeyboardInterrupt):
            print()
            return 0
        try:
            if choice == "1":
                return run_full(cfg_path)
            if choice == "2":
                return run_voice(cfg_path)
            if choice == "3":
                return run_voice(cfg_path, enable_motion=True)
            if choice == "4":
                return run_viewer()
            if choice == "5":
                return run_viewer(allow_motion=True)
            if choice == "6":
                run_check(cfg_path)
                continue
            if choice in ("0", "q", "Q"):
                return 0
            print("无效选项，请输入 0-6。")
        except LaunchError as exc:
            print(f"[launch] {exc}")
            return 1
        except KeyboardInterrupt:
            print("\n已中断。")
            return 130


# ---------------------------------------------------------------- CLI
def build_parser() -> argparse.ArgumentParser:
    ap = argparse.ArgumentParser(prog="python -m lamp_host.launcher", description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="mode")

    p_full = sub.add_parser("full", help="启动整套服务：Web 面板 + 运行时（大模型）+ 视觉进程")
    p_full.add_argument("--cfg", default=None)
    p_full.add_argument("--offline", action="store_true", help="不连 ESP32，只跑面板与大脑")
    p_full.add_argument("--no-vision", action="store_true", help="不启动视觉进程")
    p_full.add_argument("--no-voice", action="store_true", help="不开麦克风（默认走百炼语音管线）")
    p_full.add_argument("--no-browser", action="store_true", help="不自动打开浏览器")
    p_full.add_argument("--camera", default="astra")
    g = p_full.add_mutually_exclusive_group()
    g.add_argument("--serial", metavar="PORT", help="强制走 USB 串口")
    g.add_argument("--wifi", action="store_true", help="强制走 WiFi TCP（settings.device）")

    p_voice = sub.add_parser("voice", help="启动语音联调 voice_demo")
    p_voice.add_argument("--cfg", default=None)
    p_voice.add_argument("--count", type=int, default=20)
    p_voice.add_argument("--enable-motion", action="store_true", help="允许机械臂照射运动")
    p_voice.add_argument("--yes", action="store_true", help="跳过运动前确认")
    p_voice.add_argument("--offline", action="store_true", help="离线文字输入（配合 --say 单轮）")
    p_voice.add_argument("--offline-voice", action="store_true", help="本地离线语音（仅 USB 串口）")
    p_voice.add_argument("--say", default=None, help="只测一句文字口令")
    g = p_voice.add_mutually_exclusive_group()
    g.add_argument("--serial", metavar="PORT", help="强制走 USB 串口")
    g.add_argument("--wifi", action="store_true", help="强制走 WiFi TCP")

    p_view = sub.add_parser("viewer", help="启动 3D 调试台")
    p_view.add_argument("--port", metavar="PORT", default=None)
    p_view.add_argument("--allow-motion", action="store_true")

    p_check = sub.add_parser("check", help="只做环境自检")
    p_check.add_argument("--cfg", default=None)
    return ap


def main(argv: list[str] | None = None) -> int:
    argv = list(sys.argv[1:] if argv is None else argv)
    ap = build_parser()
    if not argv:
        args = ap.parse_args([])
        if sys.stdin.isatty():
            try:
                return interactive_menu()
            except LaunchError as exc:
                print(f"[launch] {exc}")
                return 1
        ap.print_help()
        return 0
    args = ap.parse_args(argv)
    try:
        if args.mode == "full":
            return run_full(args.cfg, offline=args.offline, no_vision=args.no_vision,
                            no_browser=args.no_browser, serial=args.serial, wifi=args.wifi,
                            camera=args.camera, no_voice=args.no_voice)
        if args.mode == "voice":
            return run_voice(args.cfg, serial=args.serial, wifi=args.wifi, count=args.count,
                             enable_motion=args.enable_motion, offline=args.offline,
                             offline_voice=args.offline_voice, say=args.say, yes=args.yes)
        if args.mode == "viewer":
            return run_viewer(port=args.port, allow_motion=args.allow_motion)
        if args.mode == "check":
            return run_check(args.cfg)
        ap.print_help()
        return 0
    except LaunchError as exc:
        print(f"[launch] {exc}")
        return 1


if __name__ == "__main__":
    raise SystemExit(main())