"""假 ESP32：在本机模拟 8266 端口上的文本行协议。

**只用于面板联调 / 答辩彩排，不参与真实运行。**

没有机械臂的时候，面板的「设备在线、关节角、灯光、事件流、动作按钮」全是灰的，
现场很难讲清楚它到底能干什么。这个脚本按固件 0.4.0 的实际应答格式回话：

    status  -> 五行状态（arm/mode/action/light/net/cfg）
    get     -> 两行位姿 + 四个关节角
    pose    -> 回显 textPose，0.8s 后补一条 EVT arm.arrived
    action  -> 1.5s 后补一条 EVT arm.done
    mode    -> 补一条 EVT mode
    event   -> 补一条 EVT hunch

用法::

    python -m lamp_host.panel.fake_device --port 8266
    # 另开一个窗口
    python -m lamp_host.runtime --cfg config/settings.yaml
    # 浏览器打开 http://127.0.0.1:8080

它只监听 127.0.0.1，不碰真实设备；真机测试前务必关掉，否则端口会冲突。
"""
from __future__ import annotations

import argparse
import socket
import threading
import time

ACTION_NAMES = {"home", "nod", "shake", "look_l", "look_r", "look_c",
                "alert", "greet", "sigh", "sleep", "breathe", "near"}
MODE_NAMES = {"manual", "idle", "follow", "alert", "talk"}


class FakeArm:
    def __init__(self) -> None:
        self.lock = threading.RLock()
        self.x, self.y, self.z, self.pitch = 15.0, 0.0, 15.0, -30.0
        self.joints = {"base": 0.0, "shoulder": 90.0, "elbow": -45.0, "wrist": 0.0}
        self.mode = "idle"
        self.busy = False
        self.action = ""
        self.light = (60, 50)
        self.alert_count = 0
        self.plays = 3
        self.l4 = 17.70
        self.net = "STA 127.0.0.1"

    # ---------------------------------------------------------- 文本应答
    def status_text(self) -> list[str]:
        with self.lock:
            arm = "MOVING" if self.busy else "IDLE"
            act = self.action or "-"
            return [
                "---- 状态 ----",
                f"arm={arm}  pose_known=yes  mode={self.mode}  alert_count={self.alert_count}",
                f"action={act}  step=1  busy={'yes' if self.busy else 'no'}  plays={self.plays}",
                (f"light: out={self.light[0]}/{self.light[1]}  "
                 f"target={self.light[0]}/{self.light[1]}  breathing=off  module=present"),
                f"net: {self.net}",
                (f"cfg: L4={self.l4:.2f}cm  trim=(0.0, 0.0, 0.0, 0.0)  "
                 f"source=flash"),
            ]

    def pose_text(self) -> list[str]:
        with self.lock:
            arm = "MOVING" if self.busy else "IDLE"
            return [
                (f"state={arm}  pose=({self.x:.1f}, {self.y:.1f}, {self.z:.1f})cm  "
                 f"pitch={self.pitch:.1f}"),
                (f"  base={self.joints['base']:.1f}  shoulder={self.joints['shoulder']:.1f}  "
                 f"elbow={self.joints['elbow']:.1f}  wrist={self.joints['wrist']:.1f}  ik=OK"),
            ]

    def set_pose(self, x: float, y: float, z: float, pitch: float) -> None:
        with self.lock:
            self.x, self.y, self.z, self.pitch = x, y, z, pitch

    def set_joints(self, b: float, s: float, e: float, w: float) -> None:
        with self.lock:
            self.joints = {"base": b, "shoulder": s, "elbow": e, "wrist": w}


class FakeDevice:
    def __init__(self, host: str = "127.0.0.1", port: int = 8266):
        self.host, self.port = host, port
        self.arm = FakeArm()
        self._srv: socket.socket | None = None
        self._stop = threading.Event()

    # ---------------------------------------------------------- 生命周期
    def start(self) -> None:
        srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        srv.bind((self.host, self.port))
        srv.listen(4)
        srv.settimeout(0.5)
        self._srv = srv
        print(f"[fake] 假设备已启动 {self.host}:{self.port}"
              f"（仅面板联调，不是真机）")
        while not self._stop.is_set():
            try:
                conn, addr = srv.accept()
            except socket.timeout:
                continue
            except OSError:
                break
            print(f"[fake] 上位机接入 {addr[0]}:{addr[1]}")
            threading.Thread(target=self._serve, args=(conn,), daemon=True).start()

    def stop(self) -> None:
        self._stop.set()
        if self._srv is not None:
            try:
                self._srv.close()
            except OSError:
                pass

    # ---------------------------------------------------------- 单连接
    def _serve(self, conn: socket.socket) -> None:
        buf = bytearray()
        conn.settimeout(0.2)
        try:
            while not self._stop.is_set():
                try:
                    chunk = conn.recv(4096)
                except socket.timeout:
                    continue
                if not chunk:
                    break
                buf.extend(chunk)
                while b"\n" in buf:
                    raw, _, rest = buf.partition(b"\n")
                    buf = bytearray(rest)
                    line = raw.decode("utf-8", "replace").strip()
                    if line:
                        self._handle(conn, line)
        except OSError:
            pass
        finally:
            try:
                conn.close()
            except OSError:
                pass

    def _send(self, conn: socket.socket, lines: list[str] | str) -> None:
        if isinstance(lines, str):
            lines = [lines]
        data = "".join(line + "\n" for line in lines).encode("utf-8")
        try:
            conn.sendall(data)
        except OSError:
            pass

    def _later(self, conn: socket.socket, delay: float, lines: list[str]) -> None:
        def fire() -> None:
            time.sleep(delay)
            self._send(conn, lines)
        threading.Thread(target=fire, daemon=True).start()

    def _handle(self, conn: socket.socket, line: str) -> None:
        parts = line.split()
        op = parts[0].lower()
        args = parts[1:]
        arm = self.arm

        def num(i: int, default: float = 0.0) -> float:
            try:
                return float(args[i])
            except (IndexError, ValueError):
                return default

        if op in ("help", "?"):
            self._send(conn, ["---- 假设备（仅联调）----",
                              " pose X Y Z PITCH | joint B S E W | light BRI CCT",
                              " action NAME | mode NAME | stop | home | sync | status | get"])
        elif op in ("ver", "version"):
            self._send(conn, ["LampArm fw 0.4.0-fake  servo=BUS ids=2..6  baud=115200  L4=17.70",
                              "  servo 2 : 500 (90.0 deg)"])
        elif op == "status":
            self._send(conn, arm.status_text() + ["OK status"])
        elif op in ("get",):
            self._send(conn, arm.pose_text() + ["OK get"])
        elif op == "pose":
            if len(args) < 4:
                self._send(conn, ["用法: pose X Y Z PITCH [TIME_MS]", "ERR pose"])
                return
            arm.set_pose(num(0, 15), num(1, 0), num(2, 15), num(3, -30))
            with arm.lock:
                arm.busy = True
            self._send(conn, ["pose Accepted  ik=OK"] + arm.pose_text() + ["OK pose"])
            self._later(conn, 0.8, [f"EVT arm.arrived {arm.x:.1f} {arm.y:.1f} "
                                    f"{arm.z:.1f} {arm.pitch:.1f}"])
            with arm.lock:
                arm.busy = False
        elif op in ("joint", "joints"):
            if len(args) < 4:
                self._send(conn, ["用法: joint BASE SHOULDER ELBOW WRIST", "ERR joint"])
                return
            arm.set_joints(num(0), num(1, 90), num(2, -45), num(3))
            self._send(conn, ["joint Accepted  ik=OK"] + arm.pose_text() + ["OK joint"])
        elif op == "light":
            b = max(0, min(100, int(num(0, 60))))
            c = max(0, min(100, int(num(1, 50))))
            with arm.lock:
                arm.light = (b, c)
            self._send(conn, [f"light {b}/{c}", "OK light"])
        elif op == "mode":
            name = args[0].lower() if args else ""
            if name not in MODE_NAMES:
                self._send(conn, [f"未知模式 {name}", "ERR mode"])
                return
            with arm.lock:
                arm.mode = name
            self._send(conn, [f"mode {name}", "OK mode"])
            self._later(conn, 0.1, [f"EVT mode {name}"])
        elif op == "action":
            name = args[0].lower() if args else ""
            if name not in ACTION_NAMES:
                self._send(conn, [f"未知动作 {name}", "ERR action"])
                return
            with arm.lock:
                arm.action = name
                arm.busy = True
                arm.plays += 1
                if name == "home":
                    arm.set_pose(15, 0, 15, -30)
            self._send(conn, [f"action {name} Accepted  ik=OK"] + arm.pose_text()
                       + ["OK action"])
            self._later(conn, 1.5, [f"EVT arm.done {name}"])

            def done() -> None:
                time.sleep(1.5)
                with arm.lock:
                    arm.busy = False
                    arm.action = ""
            threading.Thread(target=done, daemon=True).start()
        elif op == "stop":
            with arm.lock:
                arm.busy = False
                arm.action = ""
            self._send(conn, ["已急停", "OK stop"])
        elif op == "home":
            arm.set_pose(15, 0, 15, -30)
            arm.set_joints(0, 90, -45, 0)
            self._send(conn, ["home Accepted"] + arm.pose_text() + ["OK home"])
        elif op == "sync":
            self._send(conn, ["sync OK"] + arm.pose_text() + ["OK sync"])
        elif op == "event":
            kind = args[0].lower() if args else ""
            if kind == "hunch":
                with arm.lock:
                    arm.alert_count += 1
                    n = arm.alert_count
                self._send(conn, [f"event hunch {n}", "OK event"])
                self._later(conn, 0.2, [f"EVT hunch {n}"])
            else:
                self._send(conn, [f"event {kind}", "OK event"])
        elif op == "roll":
            self._send(conn, [f"roll {num(0):.1f} deg -> servo 2", "OK roll"])
        elif op == "diag":
            self._send(conn, ["---- 自检 ----", "state=IDLE  pose_known=yes  L4=17.70cm",
                              "OK diag"])
        elif op == "cfg":
            self._send(conn, ["cfg: L4=17.70cm  trim 0/0/0/0", "OK cfg"])
        else:
            self._send(conn, [f"未知命令 {op}", f"ERR {op}"])


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description="假 ESP32（仅面板联调）")
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=8266)
    a = ap.parse_args(argv)
    dev = FakeDevice(a.host, a.port)
    try:
        dev.start()
    except KeyboardInterrupt:
        print("\n[fake] 退出")
    finally:
        dev.stop()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
