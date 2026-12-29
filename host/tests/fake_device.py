"""光斑微调和 3D 集成测试共用的内存主控，不开放网络端口。"""
from __future__ import annotations

from collections import deque
import threading
import time

from lamp_host.brain.brain import ARM_ACTIONS

MODE_NAMES = {"manual", "idle", "follow", "alert", "talk"}


class FakeArm:
    def __init__(self) -> None:
        self.lock = threading.RLock()
        self.x, self.y, self.z, self.pitch = 15.0, 0.0, 15.0, -30.0
        self.joints = {"base": 0.0, "shoulder": 90.0, "elbow": -45.0, "wrist": 0.0}
        self.encoder = {}  # 默认跟随软位姿，可独立模拟偏差或掉线
        self.mode = "idle"
        self.busy = False
        self.action = ""
        self.focus = 400
        self.light = (60, 50)
        self.bri_max = 200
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
                 f"target={self.light[0]}/{self.light[1]}  breathing=off  module=present"
                 + ("  bri_max=200" if self.bri_max == 200 else "")),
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


class MemoryTransport:
    connected = True

    def __init__(self):
        self.arm = FakeArm()
        self.commands = []
        self.lines = deque()

    def read_line(self, timeout):
        return self.lines.popleft() if self.lines else None

    def _send(self, lines: list[str] | str) -> None:
        self.lines.extend([lines] if isinstance(lines, str) else lines)

    def send_line(self, line: str) -> None:
        self.commands.append(line)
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
            self._send(["---- 假设备（仅联调）----",
                              " pose X Y Z PITCH | joint B S E W | light BRI CCT",
                              " action NAME | mode NAME | stop | home | sync | status | get"])
        elif op in ("ver", "version"):
            self._send(["LampArm fw 0.4.0-fake  servo=BUS ids=2..6  baud=115200  L4=17.70",
                              "  servo 2 : 500 (90.0 deg)", "OK " + op])
        elif op == "status":
            self._send(arm.status_text() + ["OK status"])
        elif op in ("get",):
            self._send(arm.pose_text() + ["OK get"])
        elif op == "pose":
            if len(args) < 4:
                self._send(["用法: pose X Y Z PITCH [TIME_MS]", "ERR pose"])
                return
            arm.set_pose(num(0, 15), num(1, 0), num(2, 15), num(3, -30))
            with arm.lock:
                arm.busy = True
            self._send(["pose ACCEPTED  ik=OK"] + arm.pose_text() + ["OK pose"])
            with arm.lock:
                arm.busy = False
        elif op in ("joint", "joints"):
            if len(args) < 4:
                self._send(["用法: joint BASE SHOULDER ELBOW WRIST", "ERR joint"])
                return
            arm.set_joints(num(0), num(1, 90), num(2, -45), num(3))
            self._send(["joint ACCEPTED  ik=OK"] + arm.pose_text() + ["OK joint"])
        elif op == "light":
            b = max(0, min(arm.bri_max, int(num(0, 60))))
            c = max(0, min(100, int(num(1, 50))))
            with arm.lock:
                arm.light = (b, c)
            self._send([f"light {b}/{c}", "OK light"])
        elif op == "mode":
            name = args[0].lower() if args else ""
            if name not in MODE_NAMES:
                self._send([f"未知模式 {name}", "ERR mode"])
                return
            with arm.lock:
                arm.mode = name
            self._send([f"mode {name}", "OK mode"])
        elif op == "action":
            name = args[0].lower() if args else ""
            if name not in ARM_ACTIONS:
                self._send([f"未知动作 {name}", "ERR action"])
                return
            with arm.lock:
                arm.action = name
                arm.busy = True
                arm.plays += 1
                if name == "home":
                    arm.set_pose(15, 0, 15, -30)
            self._send([f"action {name} Accepted  ik=OK"] + arm.pose_text()
                       + ["OK action"])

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
            self._send(["已急停", "OK stop"])
        elif op == "home":
            arm.set_pose(15, 0, 15, -30)
            arm.set_joints(0, 90, -45, 0)
            self._send(["home Accepted"] + arm.pose_text() + ["OK home"])
        elif op == "sync":
            self._send(["sync OK"] + arm.pose_text() + ["OK sync"])
        elif op == "event":
            kind = args[0].lower() if args else ""
            if kind == "hunch":
                with arm.lock:
                    arm.alert_count += 1
                    n = arm.alert_count
                self._send([f"event hunch {n}", "OK event"])
            else:
                self._send([f"event {kind}", "OK event"])
        elif op == "servo" and not args:
            self._send([f"  servo 2 : {arm.focus}", "OK servo"])
        elif op == "servo" and num(0) == 2 and 0 <= num(1) <= 1000:
            arm.focus = int(num(1))
            self._send([f"servo 2 -> {int(num(1))}", "OK servo"])
        elif op == "roll":
            self._send([f"roll {num(0):.1f} deg -> servo 2", "OK roll"])
        elif op == "diag":
            state = "MOVING" if arm.busy else "IDLE"
            lines = ["---- 自检 ----", f"state={state}  pose_known=yes  L4={arm.l4:.2f}cm"]
            for key, value in arm.joints.items():
                measured = arm.encoder.get(key, value)
                if measured is None:
                    lines.append("舵机无回包，停止比对")
                    break
                lines.append(f"  {key:8s} {value:8.1f} {measured:8.1f} {value-measured:8.1f}")
            self._send(lines + ["OK diag"])
        elif op == "cfg":
            self._send(["cfg: L4=17.70cm  trim 0/0/0/0", "OK cfg"])
        else:
            self._send([f"未知命令 {op}", f"ERR {op}"])
