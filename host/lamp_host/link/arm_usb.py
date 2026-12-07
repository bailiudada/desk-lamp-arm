"""LampArm 0.2.0 的 USB 串口演示接口。"""

import math
import re
import time

from .utterance import control_text


POSE = re.compile(
    r"(?m)^state=IDLE\s+pose=\((-?\d+(?:\.\d+)?),\s*(-?\d+(?:\.\d+)?),\s*"
    r"(-?\d+(?:\.\d+)?)\)cm\s+pitch=(-?\d+(?:\.\d+)?)"
)
POSITION = re.compile(r"^\s*servo (\d+)\s*:\s*(-?\d+)\s+\(")
SERVO_IDS = range(2, 7)

ARM_MOVES = {
    "up": (0, 1, 0), "down": (0, -1, 0),
    "left": (3, 0, 0), "right": (-3, 0, 0),
    "upper_left": (3, 1, 0), "upper_right": (-3, 1, 0),
    "lower_left": (3, -1, 0), "lower_right": (-3, -1, 0),
    "pitch_up": (0, 0, 3), "pitch_down": (0, 0, -3),
}
_ARM_NAMES = re.compile(r"机械臂|机械手")
_UP = r"抬高|抬起|抬升|抬一点|升高|上升|升起|调高|上移|上抬|往上|向上|朝上|左上|右上"
_DOWN = r"降低|压低|调低|下降|放低|下移|下放|下调|往下|向下|朝下|左下|右下"
_LEFT = r"左转|左移|向左|往左|朝左|左上|左下|左边|左方|逆时针"
_RIGHT = r"右转|右移|向右|往右|朝右|右上|右下|右边|右方|(?<!逆)顺时针"
_PITCH_UP = r"向上转|往上转|朝上转|上仰|仰头|抬头"
_PITCH_DOWN = r"向下转|往下转|朝下转|下俯|俯头|低头"


def parse_height_step(text: str) -> int:
    text = control_text(text)
    text = re.sub(r"^(请帮我|请|帮我)", "", text)
    if re.fullmatch(r"(?:再)?(?:把)?(?:机械臂)?(?:抬高|升高|调高|往上抬)(?:一?点)?", text):
        return 1
    if re.fullmatch(r"(?:再)?(?:把)?(?:机械臂)?(?:降低|压低|调低|往下放)(?:一?点)?", text):
        return -1
    raise ValueError("请说「把机械臂抬高一点」或「把机械臂降低一点」")


def parse_arm_motion(text: str) -> str:
    text = control_text(text)
    if not _ARM_NAMES.search(text):
        return "up" if parse_height_step(text) == 1 else "down"
    if re.search(r"左右转|左右旋转|上下转|怎样|如何|能做什么|(?:转|抬高|降低|移动)(?:了|过)$|吗$", text):
        raise ValueError("请直接说一个现在要执行的动作")
    if re.search(r"开灯|关灯|点亮|调亮|调暗|亮度|开暖光|开白光|海洋灯", text):
        raise ValueError("请一次控制一个设备")
    for amount, unit in re.findall(r"([0-9一二三四五六七八九十百]+)(厘米|公分|cm|度|°)", text):
        allowed = ("3", "三") if unit in ("度", "°") else ("1", "一")
        if amount not in allowed:
            raise ValueError("机械臂每次升降 1 厘米、旋转或俯仰 3 度")
    pitch_up = bool(re.search(_PITCH_UP, text))
    pitch_down = bool(re.search(_PITCH_DOWN, text))
    direction = re.sub(rf"{_PITCH_UP}|{_PITCH_DOWN}", "", text)
    up, down, left, right = (bool(re.search(pattern, direction)) for pattern in (_UP, _DOWN, _LEFT, _RIGHT))
    if up and down or left and right or pitch_up and pitch_down:
        raise ValueError("机械臂口令里有相反的方向，请说一个方向")
    if pitch_up or pitch_down:
        if up or down or left or right:
            raise ValueError("请单独发出灯头俯仰指令")
        return "pitch_up" if pitch_up else "pitch_down"
    yaw = 3 if left else -3 if right else 0
    height = int(up) - int(down)
    if not yaw and not height and re.search(r"旋转|转动|转一下|转一点", direction):
        return "left"
    for move, delta in ARM_MOVES.items():
        if delta == (yaw, height, 0):
            return move
    raise ValueError("请说机械臂和方向，例如「机械臂向左上方抬一点」")


def motion_target(pose, move):
    yaw, height, pitch_step = ARM_MOVES[move]
    x, y, z, pitch = pose
    angle = math.radians(yaw)
    return (x * math.cos(angle) - y * math.sin(angle),
            x * math.sin(angle) + y * math.cos(angle), z + height, pitch + pitch_step)


class UsbArm:
    def __init__(self, name: str):
        self.name = name
        self.port = None
        self.version = ""

    def close(self):
        if self.port is not None:
            self.port.close()
            self.port = None

    def prepare(self):
        if self.port is not None:
            return
        import serial

        port = serial.Serial(port=None, baudrate=115200, timeout=0.025, write_timeout=0.25)
        port.port = self.name
        port.dtr = port.rts = False
        port.open()
        self.port = port
        try:
            # 兼容两代板子：0.2.0（S03 现场那台）和 0.4.0（仓库 esp32/ 编译出来的）
            self.version = self._query(
                "ver", lambda line: bool(re.match(r"LampArm fw 0\.[24]\.\d+\b", line)), 1.0)
        except TimeoutError as exc:
            self.close()
            raise RuntimeError(
                "机械臂固件版本不识别（只支持 LampArm 0.2.x / 0.4.x）。"
                "先用串口工具发一条 ver 看它到底回什么") from exc
        except (OSError, RuntimeError):
            self.close()
            raise

    def _send(self, text):
        self.port.reset_input_buffer()
        self.port.write((text + "\r\n").encode("ascii"))
        self.port.flush()

    def _lines(self, deadline):
        while time.monotonic() < deadline:
            line = self.port.readline().decode("utf-8", errors="replace").strip()
            if line:
                yield line

    def _query(self, text, complete, timeout=0.45):
        self._send(text)
        lines = []
        for line in self._lines(time.monotonic() + timeout):
            lines.append(line)
            if complete(line):
                return "\n".join(lines)
        raise TimeoutError(f"机械臂未完整回复 {text}")

    def positions(self):
        reply = self._query("servo", lambda line: line.startswith("servo 6 :"))
        return {int(match[1]): int(match[2]) for line in reply.splitlines()
                if (match := POSITION.match(line))}

    def _check_joints(self):
        positions = self.positions()
        invalid = [joint for joint in SERVO_IDS
                   if not (0 if joint == 2 else 125) <= positions.get(joint, -1)
                   <= (1000 if joint == 2 else 875)]
        if invalid:
            raise RuntimeError(f"舵机 {invalid} 无有效回包或位置超限")
        return positions

    def _pose(self):
        report = self._query("get", lambda line: " ik=" in line)
        match = POSE.search(report)
        # The IK status belongs to the last target. A rejected target doesn't invalidate the idle pose.
        if match is None:
            raise RuntimeError("机械臂未返回空闲位姿")
        return tuple(float(value) for value in match.groups())

    def check(self):
        self.prepare()
        diagnostic = self._query("diag", lambda line: "pose_known=" in line)
        if not re.search(r"\bstate=IDLE\s+pose_known=yes\b", diagnostic, re.IGNORECASE):
            raise RuntimeError("机械臂位姿未知或未空闲")
        positions = self._check_joints()
        return self._pose(), positions

    def step_height(self, step: int, deadline: float):
        if step not in (-1, 1):
            raise ValueError("仅支持升降 1 厘米")
        return self.move_step("up" if step == 1 else "down", deadline)

    def move_step(self, move: str, deadline: float):
        pose, before = self.check()
        x, y, z, pitch = motion_target(pose, move)
        if time.monotonic() >= deadline:
            raise TimeoutError("语音已超过两秒窗口，未发送动作")
        if not -90 <= math.degrees(math.atan2(y, x)) <= 90:
            raise ValueError("目标超过底座旋转范围，请往另一侧转")
        wire = f"pose {x:.1f} {y:.1f} {z:.1f} {pitch:.1f} 400"
        self._send(wire)
        sent = time.monotonic()
        for line in self._lines(sent + 0.4):
            if re.fullmatch(r"pose ACCEPTED\s+ik=OK", line):
                acknowledged = time.monotonic()
                break
            if line.startswith(("ERR", "pose ")):
                raise RuntimeError(f"主控拒绝动作：{line}")
        else:
            raise TimeoutError("动作已发，未收到主控确认，请现场核对")

        observed = None
        while time.monotonic() < sent + 1.0:
            try:
                current = self.positions()
            except TimeoutError:
                continue
            if any(joint in current and abs(current[joint] - before[joint]) >= 4
                   for joint in range(3, 7)):
                observed = time.monotonic()
                break
        return sent, acknowledged, observed
