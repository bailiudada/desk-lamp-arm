"""小灯统一入口。全功能、快速调试和模拟共用面板与 3D 调试台。"""
from __future__ import annotations

import argparse
import importlib.util
import http.client
from contextlib import contextmanager
import os
import socket
import subprocess
import tempfile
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
                     video_out: str | None = None,
                     no_window: bool = True) -> list[str]:
    # 每个推理帧发布一次坐标，预览 JPEG 仍按独立帧率刷新。
    cmd = _python_prefix(python) + ["-m", VISION_MODULE, "--camera", camera,
                                    "--state", state, "--state-every", "0"]
    if video_out:
        cmd += ["--video-out", video_out]
    if no_window:
        cmd.append("--no-window")
    return cmd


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
    print(f"  百炼 key: {'已配置（DPAPI 可读）' if key_ok else '未配置，云端听写和决策可能不可用'}")

    print(f"  主线语音 : 百炼 Qwen Audio 3.1 Streaming + CosyVoice/Windows"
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
    print(f"  3D调试台: http://{host}:{port}/viewer/（与主面板共用端口）")
    return 0


def _fresh_calibration(cfg: dict, camera: str, env: dict, output: Path) -> None:
    from .vision.depth import Calib
    import numpy as np

    offset = settings.get(cfg, "calibration.paper_offset_cm", [0, 0])
    yaw = settings.get(cfg, "calibration.paper_yaw_deg", 0)
    try:
        marker_x = float(settings.get(cfg, "calibration.marker_cm", 5.2))
        marker_y = float(settings.get(cfg, "calibration.marker_y_cm", marker_x))
        height = float(settings.get(cfg, "calibration.phone_height_cm", 0.8))
        if not (all(np.isfinite((marker_x, marker_y, height)))
                and marker_x > 0 and marker_y > 0 and height >= 0):
            raise ValueError
    except (TypeError, ValueError) as exc:
        raise LaunchError("请检查标记黑框的 X/Y 边长和离桌高度（cm）") from exc
    print(f"[1/3] ArUco 标定 · 黑框 X {marker_x:g} cm、Y {marker_y:g} cm，标记离桌 {height:g} cm")
    print(f"标记中心偏移 {offset} cm，朝向 {yaw}°。图片在 host/tools/calib_marker_4x4_50_id0.png")
    print("将标记平放在桌面上。偏航为 0° 时，让图片上方朝灯座零度正前方。确认预览轴向后按空格，Q / Esc 取消。", flush=True)
    cmd = _python_prefix(sys.executable) + [
        "-u", "-m", "tools.calib_marker", "--camera", camera,
        "--marker-id", "0", "--marker-cm", str(marker_x), "--marker-y-cm", str(marker_y),
        "--phone-height-cm", str(height),
        "--auto-continue", "--out", str(output),
    ]
    rc = subprocess.call(cmd, cwd=str(HOST_DIR), env=env)
    if rc or not output.is_file():
        raise LaunchError("标定失败或取消，未启动联调。请重新打开启动入口。")
    try:
        result = Calib.load(output)
        residual = result.residual_mm or {}
        mean, peak = float(residual["mean"]), float(residual["max"])
        if not (0 <= mean <= 10 and mean <= peak <= 15
                and np.isfinite(result.matrix).all()
                and np.linalg.matrix_rank(result.matrix) == 4):
            raise ValueError("外参矩阵无效或误差超限")
    except (OSError, ValueError, TypeError, KeyError, AttributeError) as exc:
        raise LaunchError(f"本轮标定数据无效，未启动联调。{exc}") from exc
    print(f"[1/3] 标定通过，平均误差 {mean:g} mm，最大误差 {peak:g} mm。可以拿走手机，保持相机不动。", flush=True)


def _wait_depth(vision, ready: Path, timeout: float = 90) -> None:
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if vision.poll() is not None:
            raise LaunchError(f"视觉进程退出（code={vision.returncode}），未启动联调。")
        if ready.is_file():
            return
        time.sleep(0.2)
    raise LaunchError("未收到本轮已标定的深度画面，请检查 Astra、OpenNI2 和视觉模型。")


def existing_panel(cfg, no_browser=False):
    host, port = _panel_address(cfg)
    if not _port_open(host, port):
        return False
    client = http.client.HTTPConnection(host, port, timeout=2)
    try:
        client.request("GET", "/")
        page = client.getresponse().read(16384)
        if b'id="panel-token"' not in page or b'href="/viewer/"' not in page:
            raise LaunchError(f"端口 {port} 已被其他服务占用，请检查旧面板。")
    except (OSError, http.client.HTTPException) as exc:
        raise LaunchError(f"端口 {port} 正忙，请检查已有服务。") from exc
    finally:
        client.close()
    url = f"http://{host}:{port}/"
    from .panel import PANEL_VERSION
    if f'name="panel-version" content="{PANEL_VERSION}"'.encode() not in page:
        print(f"[launch] {url} 正在运行旧版后台。请点停止全部，等服务退出后重新启动，刷新网页不会加载新代码。")
    else:
        print(f"[launch] 已有服务运行，直接复用 {url}。换模式请先点停止全部。")
    if not no_browser:
        webbrowser.open(url)
    return True


@contextmanager
def single_launch():
    # 标定完成前 8080 尚未监听，双击两次也不能同时占相机。
    folder = HOST_DIR / "runs"
    folder.mkdir(exist_ok=True)
    with (folder / "launcher.lock").open("a+b") as handle:
        try:
            if sys.platform == "win32":
                import msvcrt
                handle.seek(0)
                msvcrt.locking(handle.fileno(), msvcrt.LK_NBLCK, 1)
            else:
                import fcntl
                fcntl.flock(handle, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except OSError as exc:
            raise LaunchError("另一启动或调试进程正在运行，请勿重复开启。") from exc
        yield


def run_full(cfg_path: str | None = None, *, offline: bool = False, no_vision: bool = False,
             no_browser: bool = False, serial: str | None = None, wifi: bool = False,
             camera: str = "astra", no_voice: bool = False, debug=False) -> int:
    cfg = settings.load(cfg_path)
    cfg.setdefault("panel", {})["host"] = "127.0.0.1"
    if existing_panel(cfg, no_browser):
        return 0
    if debug:
        no_vision = no_voice = True
    fresh = not offline and not no_vision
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
    runtime_cmd = build_runtime_cmd(python, real_brain=not debug, device=device, offline=offline,
                                    no_voice=no_voice)
    runtime_cmd.append("--unified")
    if debug:
        runtime_cmd.append("--debug-only")
    vision_cmd = None if no_vision else build_vision_cmd(
        python, camera=camera, state=settings.get(cfg, "vision.state") or "runs/state.json",
        video_out=settings.get(cfg, "vision.frame") or "runs/frame.jpg")
    lines = [f"设备   : {device.describe() if device else '离线（不连设备）'}",
             f"运行时 : {' '.join(runtime_cmd[3:])}"]
    if vision_cmd:
        lines.append(f"视觉   : {' '.join(vision_cmd[3:])}")
    _print_plan("启动整套服务", lines)

    runtime = None
    vision = None

    env = dict(os.environ)
    if camera == "astra" and not env.get("OPENNI2_REDIST"):
        sdk_root = HOST_DIR / "runs" / "astra-pro-deps" / "openni-sdk"
        dll = next(sdk_root.glob("OpenNI_*/Win64-Release/sdk/libs/OpenNI2.dll"), None)
        if dll:
            env["OPENNI2_REDIST"] = str(dll.parent)
    env["LAMP_CFG"] = str(Path(cfg["_path"]).resolve())
    env["PYTHONUNBUFFERED"] = "1"

    def _spawn_runtime() -> subprocess.Popen:
        return subprocess.Popen(runtime_cmd, cwd=str(HOST_DIR), env=env)

    try:
        if fresh:
            latest = HOST_DIR / (settings.get(cfg, "vision.depth.calib") or "calib/latest_T.json")
            latest.parent.mkdir(parents=True, exist_ok=True)
            # 每次独立的空目录。标定工具取消时也可能返回 0，绝不检查上轮的 latest_T。
            with tempfile.TemporaryDirectory(prefix="startup-", dir=latest.parent) as folder:
                output = Path(folder) / "T.json"
                ready = Path(folder) / "depth.ready"
                _fresh_calibration(cfg, camera, env, output)
                print("[2/3] 正在加载物品检测、人体姿态和深度视觉…", flush=True)
                vision_cmd += ["--depth", "--calib", str(output), "--ready-file", str(ready)]
                vision = subprocess.Popen(vision_cmd, cwd=str(HOST_DIR), env=env)
                _wait_depth(vision, ready)
                # 视觉已将本轮外参加载到内存，成功后才原子更新供独立工具使用的副本。
                output.replace(latest)
            print("[3/3] 启动主控连接、云端大模型、主动感知和控制面板…", flush=True)
        runtime = _spawn_runtime()
        runtime_started_at = time.monotonic()
        host, port = _panel_address(cfg)
        panel_ready = _wait_port(host, port, timeout=25.0, runtime=runtime)
        if runtime.poll() is not None:
            print(f"[launch] 运行时提前退出（code={runtime.returncode}）")
            return runtime.returncode or 1

        if vision_cmd and vision is None:
            vision = subprocess.Popen(vision_cmd, cwd=str(HOST_DIR), env=env)
            time.sleep(1.0)
            if vision.poll() is not None:
                print(f"[launch] 视觉进程启动后退出（code={vision.returncode}），面板继续运行；"
                      f"请检查相机/依赖，或用 --no-vision 跳过。")
                vision = None

        url = f"http://{host}:{port}/"
        if panel_ready:
            print(f"[launch] 主面板 {url}   3D 调试 {url}viewer/   手机配对 {url}show")
            if not no_browser:
                try:
                    webbrowser.open(url)
                except Exception:
                    pass
        else:
            raise LaunchError(f"面板端口 {host}:{port} 未就绪，请检查运行时日志。")
        print("[launch] 启动完成，点主面板的「停止全部」或按 Ctrl+C 退出。", flush=True)

        warned_vision = False
        restart_delay = 1.0
        while True:
            rc = runtime.poll()
            if rc == 0:
                print("[launch] 已收到退出请求，关闭其余服务。")
                return 0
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
    except OSError as exc:
        raise LaunchError(f"无法启动联调，{exc}") from exc
    except KeyboardInterrupt:
        print("\n[launch] 正在停止…")
        if runtime is not None and runtime.poll() is None:
            try:
                runtime.wait(timeout=6)
            except subprocess.TimeoutExpired:
                pass
        return 0
    finally:
        if vision is not None:
            _terminate(vision)
        if runtime is not None:
            _terminate(runtime)


# ---------------------------------------------------------------- 交互菜单
HOTSPOT = str(HOST_DIR / "config" / "settings.hotspot.yaml")
MENU = """
小灯 · 统一启动
  1  全部启动    手机标定 → 视觉、语音、主面板、手机遥控、3D 真机调试
  2  快速调试    主面板、手机遥控、3D 真机调试，跳过标定和云端
  3  离线模拟    主面板和 3D 预览，不连接真机
  4  环境自检
  0  退出
"""


def interactive_menu():
    print(MENU, flush=True)
    if sys.platform == "win32" and sys.stdin.isatty():
        key = subprocess.call(["choice", "/C", "12340", "/N", "/T", "5", "/D", "1",
                               "/M", "5 秒后自动全部启动，按数字选择："])
        option = str(key) if 1 <= key <= 4 else "0"
    else:
        option = input("选择 [1]: ").strip() or "1"
    if option == "1":
        return run_full(HOTSPOT, wifi=True)
    if option in ("2", "3"):
        return run_full(HOTSPOT, debug=True, offline=option=="3", wifi=option=="2")
    if option == "4":
        return run_check(HOTSPOT)
    return 0


def build_parser() -> argparse.ArgumentParser:
    ap = argparse.ArgumentParser(prog="python -m lamp_host.launcher", description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="mode")
    sub.add_parser("menu", help="统一启动菜单")
    for name, label in (("debug", "真机调试与展示"), ("simulate", "不连接设备的离线模拟")):
        option = sub.add_parser(name, help=label)
        option.add_argument("--cfg", default=HOTSPOT)
        option.add_argument("--no-browser", action="store_true")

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

    p_check = sub.add_parser("check", help="只做环境自检")
    p_check.add_argument("--cfg", default=None)
    return ap


def main(argv: list[str] | None = None) -> int:
    argv = list(sys.argv[1:] if argv is None else argv)
    ap = build_parser()
    if not argv:
        if not sys.stdin.isatty():
            ap.print_help()
            return 0
        argv = ["menu"]
    args = ap.parse_args(argv)
    try:
        cfg = settings.load(getattr(args, "cfg", HOTSPOT))
        if existing_panel(cfg, getattr(args, "no_browser", False)):
            return 0
        with single_launch():
            if args.mode == "menu":
                return interactive_menu()
            if args.mode in ("debug", "simulate"):
                return run_full(args.cfg, debug=True, offline=args.mode=="simulate",
                                wifi=args.mode=="debug", no_browser=args.no_browser)
            if args.mode == "full":
                return run_full(args.cfg, offline=args.offline, no_vision=args.no_vision,
                                no_browser=args.no_browser, serial=args.serial, wifi=args.wifi,
                                camera=args.camera, no_voice=args.no_voice)
            if args.mode == "check":
                return run_check(args.cfg)
        return 0
    except (KeyboardInterrupt, EOFError):
        return 0
    except LaunchError as exc:
        print(f"[launch] {exc}")
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
