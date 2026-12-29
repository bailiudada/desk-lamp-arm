#!/usr/bin/env python3
"""
串口调试工具 —— 给 ESP32 固件发指令、看回包。

依赖： pip install pyserial

用法：
    python serial_cli.py COM3                 # 进入交互模式
    python serial_cli.py COM3 -c "pose 20 0 15 -30"
    python serial_cli.py COM3 --list          # 列出串口

用法（网络）：
    python serial_cli.py --tcp 192.168.1.23        # 连 ESP32 的 TCP 8266
    python serial_cli.py --tcp 192.168.4.1:8266

交互命令：
    version                          查询版本
    status                           全局状态（模式/动作/灯光/网络）
    pose X Y Z PITCH [TIME_MS]       世界坐标绝对运动（cm / 度）
    joint BASE SHOULDER ELBOW WRIST  关节角绝对运动（度）
    get                              查询当前位姿与关节角
    servo                            回读 2..6 五个舵机位置
    servo ID POS [TIME_MS]           单舵机直控（0..1000）
    roll DEG                         灯头自转（2 号舵机）
    light BRIGHT CCT                 亮度 0-200 / 色温 0-100，均为整数
    lightmode NAME BRIGHT            场景亮度 0-200，0 关灯，呼吸/彩虹开启后固定 35/60
    home [TIME_MS]                   回机械零点
    actions                          动作表
    action NAME                      播放动作（nod / shake / alert / breathe ...）
    mode [NAME]                      查/设模式 manual/idle/follow/alert/talk
    event TYPE [X Y Z]               投递事件 object/lost/hunch/posture/voice
    cfg [l4 CM | trim AXIS DEG | save | reset]   标定参数
    net                              网络状态
    wifi SSID PASS                   现场改 WiFi 账号
    stop                             立即停止
    sync                             回读舵机并同步软位姿
    text <一行命令>                   以纯文本方式发送（如 text help）
    raw 55 55 02 21                  直接发原始字节
    quit                             退出

说明：1 号夹爪舵机已拆除，总线舵机编号为 2..6。
帧格式： 0x55 0x55 LEN CMD PAYLOAD...   其中 LEN = 载荷长度 + 2
"""

import argparse
import struct
import sys
import time

try:
    import serial
    import serial.tools.list_ports
except ImportError:
    print("需要 pyserial： pip install pyserial")
    sys.exit(1)

HEADER = 0x55
BRIGHTNESS_MAX = 200


def build_frame(cmd: int, payload: bytes = b"") -> bytes:
    return bytes([HEADER, HEADER, len(payload) + 2, cmd]) + payload


def cmd_pose(x, y, z, pitch, t_ms=0):
    return build_frame(0x20, struct.pack("<hhhhH", int(round(x * 10)),
                                         int(round(y * 10)),
                                         int(round(z * 10)),
                                         int(round(pitch * 10)),
                                         int(t_ms)))


def cmd_joints(b, s, e, w, t_ms=0):
    return build_frame(0x22, struct.pack("<hhhhH", int(round(b * 10)),
                                         int(round(s * 10)),
                                         int(round(e * 10)),
                                         int(round(w * 10)),
                                         int(t_ms)))


def light_value(value, limit):
    raw = str(value)
    if not raw.isascii() or not raw.isdecimal() or int(raw) > limit:
        raise ValueError(f"灯光参数必须是 0–{limit} 的整数")
    return int(raw)


def cmd_light(bright, cct):
    return build_frame(0x23, bytes([light_value(bright, BRIGHTNESS_MAX), light_value(cct, 100)]))


def cmd_servo_move(moves, t_ms=500):
    """moves: [(id, pos), ...]，走厂家兼容的 0x03 多舵机脉宽命令"""
    body = struct.pack("<BH", len(moves), int(t_ms))
    for sid, pos in moves:
        body += struct.pack("<BH", int(sid), int(pos))
    return build_frame(0x03, body)


STATUS = {0: "OK", 1: "已受理", 2: "忙", 3: "未就绪", 4: "不可达",
          5: "超限位", 6: "参数错误"}
IK = {0: "OK", 1: "超出臂展", 2: "过近", 3: "底座超限", 4: "肩超限",
      5: "肘超限", 6: "腕超限", 7: "非法输入"}


class Link:
    """串口 / TCP 共用的收发逻辑：只要求子类实现 _write 与 _read"""

    def __init__(self):
        self.buf = bytearray()

    def _write(self, data: bytes):
        raise NotImplementedError

    def _read(self, n: int) -> bytes:
        raise NotImplementedError

    def send(self, data: bytes):
        self._write(data)

    def read_frames(self, timeout=0.6):
        """收若干完整帧"""
        end = time.time() + timeout
        frames = []
        while time.time() < end:
            chunk = self._read(64)
            if chunk:
                self.buf.extend(chunk)
            while len(self.buf) >= 4:
                if self.buf[0] != HEADER or self.buf[1] != HEADER:
                    self.buf.pop(0)
                    continue
                ln = self.buf[2]
                total = ln + 2
                if len(self.buf) < total:
                    break
                frame = bytes(self.buf[:total])
                del self.buf[:total]
                frames.append(frame)
            if frames:
                break
        return frames

    def read_text(self, timeout=0.8, quiet=0.15):
        """收文本应答（固件对文本命令回的是纯文本）"""
        end = time.time() + timeout
        buf = bytearray()
        while time.time() < end:
            chunk = self._read(256)
            if chunk:
                buf.extend(chunk)
                end = time.time() + quiet
        if buf:
            print(buf.decode("utf-8", "replace").rstrip())
        return bytes(buf)


class SerialLink(Link):
    def __init__(self, port, baud):
        super().__init__()
        self.ser = serial.Serial(port, baud, timeout=0.05)
        time.sleep(0.2)

    def _write(self, data: bytes):
        self.ser.write(data)
        self.ser.flush()

    def _read(self, n: int) -> bytes:
        return self.ser.read(n)


class TcpLink(Link):
    """连 ESP32 的 TCP 服务（默认 8266）。协议与串口完全一致，解析代码复用。"""

    def __init__(self, host, port=8266, timeout=2.0):
        super().__init__()
        import socket
        self.sock = socket.create_connection((host, port), timeout=timeout)
        self.sock.settimeout(0.05)

    def _write(self, data: bytes):
        self.sock.sendall(data)

    def _read(self, n: int) -> bytes:
        try:
            return self.sock.recv(n)
        except Exception:
            return b""


def parse_reply(frame: bytes):
    cmd = frame[3] & 0x7F
    payload = frame[4:]
    if cmd == 0x21 and len(payload) >= 19:
        st = payload[0]
        x, y, z, p = struct.unpack("<hhhh", payload[1:9])
        b, s, e, w = struct.unpack("<hhhh", payload[9:17])
        return (f"状态={st} 位姿=({x/10:.1f},{y/10:.1f},{z/10:.1f})cm "
                f"pitch={p/10:.1f}deg\n"
                f"          关节=底座{b/10:.1f} 肩{s/10:.1f} 肘{e/10:.1f} 腕{w/10:.1f}")
    if cmd == 0x0D and len(payload) >= 16:
        out = []
        for i in range(5):
            sid = payload[1 + i * 3]
            pos = struct.unpack("<H", payload[2 + i * 3:4 + i * 3])[0]
            if pos == 0xFFFF:
                out.append(f"{sid}:无应答")
            else:
                out.append(f"{sid}:{pos}")
        return "舵机位置 " + " ".join(out)
    if cmd == 0x01 and len(payload) >= 3:
        return f"版本 payload={list(payload)}"
    if len(payload) >= 2:
        return (f"结果={STATUS.get(payload[0], payload[0])} "
                f"逆解={IK.get(payload[1], payload[1])}")
    return f"raw {frame.hex(' ')}"


def handle_line(link: Link, line: str):
    parts = line.strip().split()
    if not parts:
        return True
    op = parts[0].lower()
    args = parts[1:]

    try:
        if op in ("quit", "exit", "q"):
            return False
        elif op == "version":
            link.send(build_frame(0x01))
        elif op == "pose":
            t = float(args[4]) if len(args) > 4 else 0
            link.send(cmd_pose(*map(float, args[:4]), t_ms=t))
        elif op in ("joint", "joints"):
            t = float(args[4]) if len(args) > 4 else 0
            link.send(cmd_joints(*map(float, args[:4]), t_ms=t))
        elif op == "get":
            link.send(build_frame(0x21))
        elif op == "servo":
            if not args:
                link.send(build_frame(0x0D))
            else:
                t = float(args[2]) if len(args) > 2 else 500
                link.send(cmd_servo_move([(int(args[0]), int(args[1]))], t))
        elif op == "roll":
            # 与固件 rollToServo 一致：pos = 125 + (90 - roll) * 750/180
            deg = float(args[0])
            pos = round(125 + (90 - deg) * 750 / 180)
            link.send(cmd_servo_move([(2, pos)], 300))
        elif op in ("home", "reset"):
            t = float(args[0]) if args else 1500
            link.send(build_frame(0x0C, struct.pack("<H", int(t))))
        elif op == "text":
            payload = (" ".join(args) + "\n").encode()
            link.send(payload)
            link.read_text()
            return True
        elif op in ("help", "?"):
            print(__doc__)
            return True
        elif op == "light":
            if len(args) != 2:
                raise ValueError()
            link.send(cmd_light(args[0], args[1]))
        elif op == "lightmode":
            if len(args) != 2:
                raise ValueError()
            link.send(f"lightmode {args[0]} {light_value(args[1], BRIGHTNESS_MAX)}\n".encode())
            link.read_text()
            return True
        elif op == "stop":
            link.send(build_frame(0x24))
        elif op == "sync":
            link.send(build_frame(0x25))
        elif op == "raw":
            link.send(bytes(int(a, 16) for a in args))
        elif op in ("status", "actions", "action", "mode", "event", "cfg", "net", "wifi"):
            # 这些命令走文本通道：固件的文本应答本来就是给人看的
            link.send((" ".join(parts) + "\n").encode())
            link.read_text()
            return True
        else:
            print(f"未知命令：{op}")
            return True
    except (ValueError, IndexError):
        print("参数不对，看看文件头的用法说明")
        return True

    for f in link.read_frames():
        print("  <- " + parse_reply(f))
    return True


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("port", nargs="?", help="串口设备，如 COM3")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--tcp", help="改为连网络：HOST[:PORT]，默认端口 8266")
    ap.add_argument("-c", "--command", help="执行一条命令后退出")
    ap.add_argument("--list", action="store_true", help="列出串口")
    a = ap.parse_args()

    if a.list:
        for p in serial.tools.list_ports.comports():
            print(f"{p.device}\t{p.description}")
        return

    if a.tcp:
        host, _, port = a.tcp.partition(":")
        link = TcpLink(host, int(port) if port else 8266)
        print(f"已连接 {host}:{port or 8266}，输入 help 查看命令")
    else:
        if not a.port:
            ap.error("需要指定串口（如 COM3）或用 --tcp HOST")
        link = SerialLink(a.port, a.baud)
        print(f"已连接 {a.port} @ {a.baud}，输入 help 查看命令")

    if a.command:
        handle_line(link, a.command)
        return

    while True:
        try:
            line = input("> ")
        except (EOFError, KeyboardInterrupt):
            break
        if not handle_line(link, line):
            break


if __name__ == "__main__":
    main()
