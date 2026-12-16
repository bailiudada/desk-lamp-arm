"""第三周联调：百炼听写、桌面坐标、主控回执和 Windows 本地播报。"""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
import re
import time

from .brain.brain import Plan, ToolCall
from .config import settings
from .link.lamp_usb import _BREATH_MODES, _MODE_SETTINGS
from .runtime import Runtime
from .voice.lamp import parse_voice_lamp
from .voice.offline import recognize_local
from .voice.paraformer import NoSpeech, VoiceConnectionTimeout, configuration, recognize
from .voice.speaker import WindowsSpeaker


def read_detections(path: Path, now: float | None = None) -> list[dict] | None:
    """Only accept recent coordinates in the agreed cm schema.

    严格模式：带 frame/unit/valid/n_points 的标定结果，要求 desk/cm、valid 且 n_points>=30。
    临时放宽：main 视觉引擎目前只输出近似坐标（无这些字段，z=0），按 approx 收下供查询，
    但不能用于照射；PR#4 的 mode=approx 也按同一规则收下。
    """
    try:
        payload = json.loads(path.read_text(encoding="utf-8"))
        stamp = payload["ts"]
        detections = payload["detections"]
    except (OSError, ValueError, TypeError, KeyError):
        return None
    now = time.time() if now is None else now
    if (type(stamp) not in (int, float) or not -0.5 <= now - stamp <= 2.5
            or not isinstance(detections, list)):
        return None
    objects = []
    for item in detections:
        if not isinstance(item, dict):
            continue
        name = item.get("name")
        if not isinstance(name, str) or not name.strip():
            continue
        xyz = [item.get(axis) for axis in "xyz"]
        finite = all(type(v) in (float, int) and math.isfinite(v) for v in xyz)
        has_schema = any(key in item for key in ("frame", "unit", "valid", "n_points", "mode"))
        if has_schema:
            if item.get("frame") != "desk" or item.get("unit") != "cm":
                continue
            approx = item.get("mode") == "approx"
            if approx:
                valid = finite
            else:
                valid = (item.get("valid") is True and type(item.get("n_points")) is int
                         and item["n_points"] >= 30 and finite)
        else:
            # main 视觉引擎的旧近似载荷：只有 name/x/y/z（z 恒为 0），没有标定字段。
            approx = True
            valid = finite
        if not valid and not has_schema:
            continue
        objects.append(dict(zip("xyz", xyz if valid else (None,) * 3),
                            name=name.strip(), valid=valid, approx=approx))
    return objects if objects or not detections else None


def illumination_pose(target: dict) -> dict | None:
    """指向物体上表面。固件 pose 接收灯头出光口的位置。"""
    radius = math.hypot(target["x"], target["y"])
    pitch, clearance = -70, 8
    setback = clearance / math.tan(math.radians(-pitch))
    if radius <= setback:
        return None
    scale = 1 - setback / radius
    return {"x": target["x"] * scale, "y": target["y"] * scale,
            "z": target["z"] + clearance, "pitch": pitch}


class VoiceDemo:
    def __init__(self, runtime: Runtime, state: Path, enable_motion: bool):
        self.runtime = runtime
        self.state = state
        self.enable_motion = enable_motion
        self.brightness, self.cct, self.scene = 0, 50, None

    def _refresh(self):
        ctx = self.runtime.ctx
        objects = read_detections(self.state)
        if objects is None:
            ctx.state.objects = []
            ctx.state.vision_ts = None
        else:
            ctx.set_objects(objects)

    def _lamp(self, args):
        mode = args.get("mode")
        if mode is not None:
            default, warmth = _MODE_SETTINGS[mode]
            brightness, cct = args.get("brightness", default), 100 - warmth
        else:
            brightness = args.get("brightness", self.brightness + args.get("brightness_step", 0))
            cct = 100 - args["cct"] if "cct" in args else self.cct - args.get("cct_step", 0)
            if brightness > 0 and "cct" not in args and "cct_step" not in args:
                if self.scene in _BREATH_MODES:
                    return "呼吸灯使用固定亮度，请先换一个灯效。", False
                mode = self.scene
        if mode is not None:
            cct = 100 - _MODE_SETTINGS[mode][1]
        brightness, cct = max(0, min(100, brightness)), max(0, min(100, cct))
        link = self.runtime.link
        if mode:
            link.light_mode(mode, brightness)
        else:
            link.light(brightness, cct)
        if not link.last_ok:
            return "机械臂主控没有接受灯光指令。", False
        self.brightness, self.cct, self.scene = brightness, cct, mode
        return ("已关灯。" if brightness == 0 else f"已下发亮度百分之{brightness}。"), True

    def turn(self, text):
        rt = self.runtime
        self._refresh()
        ctx = rt.ctx
        ctx.note_utterance(text)
        asks_point = any(word in text for word in ("照", "指向", "打光"))
        asks_find = any(word in text for word in ("在哪", "位置", "坐标", "找一下"))
        target_request = asks_point or asks_find
        lamp = None
        negative = re.search(r"不要|别|不用|取消|不想|禁止|停止", text)
        if not target_request and not negative:
            try:
                lamp = parse_voice_lamp(text)
            except ValueError:
                pass
        if negative:
            reply = "请说出一条明确的操作指令。"
            info = {"source": "local", "tools_ok": False, "target": target_request}
        elif lamp is not None:
            reply, confirmed = self._lamp(lamp)
            info = {"source": "local_lamp", "tools_ok": confirmed, "target": False}
        else:
            plan = rt.brain.handle(text, ctx.snapshot(text))
            source = "local" if rt.brain.primary is None or rt.brain.degraded else "dashscope"
            self._refresh()  # 云请求耗时期间可能有了新帧，也可能已经掉线。
            if target_request:
                target_tools = {"arm.point_at", "vision.find"} if asks_point else {"vision.find"}
                if source == "dashscope" and not any(call.name in target_tools for call in plan.calls):
                    source = "local_target"
                reply, confirmed = self._target(text, asks_point)
            else:
                # 自然对话可以播报模型原话。执行类命令必须走明确的控灯或物体指向路径。
                confirmed = False
                reply = ("请明确说明想调哪种灯光，或要照哪个物品。" if plan.calls else
                         plan.reply or "请再说一次。")
            info = {"source": source, "tools_ok": confirmed, "target": target_request}
        ctx.note_reply(reply)
        return reply, info

    def _target(self, text: str, point: bool):
        rt = self.runtime
        if not rt.ctx.vision_ready:
            return "暂时没有新的标定深度坐标。", False
        named = [obj for obj in rt.ctx.state.objects if obj["name"] in text]
        if len(named) != 1:
            return "请指定画面中唯一一个物品。", False
        target = named[0]
        name = target["name"]
        if not target["valid"]:
            return f"看到了{name}，有效点云不足。", False
        if point and target.get("approx"):
            return f"{name}目前只有未标定的近似坐标，不能用于照射。", False
        calls = [ToolCall("vision.find", {"item": name})]
        if point and self.enable_motion:
            pose = illumination_pose(target)
            if pose is None:
                return f"{name}太靠近底座，无法留出照射空间。", False
            calls.append(ToolCall("arm.point_at", pose))
        notes = rt.execute(Plan(calls=calls))
        if not notes or any(note.startswith("✗") for note in notes):
            return f"{name}的指令未确认，请检查坐标、位姿和连接。", False
        if point and not self.enable_motion:
            return f"已找到{name}，本轮没有启用机械臂运动。", False
        if point:
            return f"机械臂已接受照射{name}的指令。", True
        x, y, z = (target[axis] for axis in "xyz")
        if target.get("approx"):
            return f"{name}的近似桌面坐标约为{x:.1f}、{y:.1f}、{z:.1f}厘米（未深度标定）。", True
        return f"{name}的桌面坐标是{x:.1f}、{y:.1f}、{z:.1f}厘米。", True


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--cfg")
    parser.add_argument("--arm-port", help="机械臂主控串口；省略时用设置中的 TCP")
    parser.add_argument("--choose-arm-port", action="store_true", help="显示串口并选择机械臂主控")
    parser.add_argument("--mic", type=int)
    parser.add_argument("--state", type=Path, default=Path("runs/state.json"))
    parser.add_argument("--count", type=int, default=20)
    parser.add_argument("--log", type=Path, default=Path("runs/voice-acceptance.jsonl"))
    parser.add_argument("--enable-motion", action="store_true")
    modes = parser.add_mutually_exclusive_group()
    modes.add_argument("--offline", action="store_true", help="离线文字输入和本地播报")
    modes.add_argument("--offline-voice", action="store_true", help="本地 Paraformer 中文控灯和 Windows 播报")
    parser.add_argument("--say", help="用文字只测试一轮")
    parser.add_argument("--speaker-test", action="store_true", help="只测试 Windows 当前输出")
    args = parser.parse_args(argv)
    if args.count < 1:
        parser.error("--count 至少为 1")

    if args.offline_voice and args.enable_motion:
        parser.error("离线语音仅用于控灯")
    offline = args.offline or args.offline_voice
    with WindowsSpeaker(natural=not offline) as speaker:
        if args.speaker_test:
            speaker.speak("您好，机械臂台灯的扬声器已准备好。")
            voice_name = "龙婉" if speaker.last_source == "cosyvoice" else "Windows 本地普通话"
            print(f"试音音色：{voice_name}", flush=True)
            return 0
        if args.choose_arm_port and not args.arm_port:
            from serial.tools.list_ports import comports

            ports = sorted(port for port in comports() if not port.hwid.startswith("BTHENUM"))
            if not ports:
                parser.error("没有串口，请先接机械臂主控的 USB 数据线")
            for number, port in enumerate(ports, 1):
                print(f"{number}. {port.device}  {port.description}")
            choice = input("输入机械臂主控串口的序号：").strip()
            if not choice.isascii() or not choice.isdigit() or not 1 <= int(choice) <= len(ports):
                parser.error("无效的串口序号")
            args.arm_port = ports[int(choice) - 1].device
        cfg = settings.load(args.cfg)
        device = cfg.setdefault("device", {})
        device.update(connect_timeout_s=0.6, cmd_timeout_s=0.5)
        if args.arm_port:
            device["serial_port"] = args.arm_port
        cfg.setdefault("brain", {}).update(timeout_s=0.9, retry=False, max_tokens=120)
        if args.offline_voice and not device.get("serial_port"):
            parser.error("离线语音请使用 --arm-port 或 --choose-arm-port 连接主控 USB")
        rt = Runtime(cfg, with_panel=False, stub_brain=offline)
        try:
            status = rt.link.status()
            if not rt.link.last_ok:
                raise RuntimeError("主控未返回版本兼容的状态回执，请核对端口和固件")
            demo = VoiceDemo(rt, args.state, args.enable_motion)
            demo.brightness, demo.cct = status.light_bri, status.light_cct
            return run(demo, speaker, args)
        finally:
            rt.shutdown()


def run(demo, speaker, args):
    args.log.parent.mkdir(parents=True, exist_ok=True)
    total = 1 if args.say is not None else args.count
    accepted = 0
    lamp_trials = lamp_confirmed = 0
    offline_trials = offline_recognized = 0
    mode = "text" if args.offline else "offline_paraformer" if args.offline_voice else "dashscope"
    with args.log.open("a", encoding="utf-8") as log:
        session = time.time_ns()
        for number in range(1, total + 1):
            speech_end = None
            text = args.say
            row = {"session": session, "trial": number}
            try:
                if text is None and mode == "dashscope":
                    try:
                        with recognize(configuration(), args.mic, manual_submit=False) as result:
                            text, _, speech_end = result
                        row["asr_source"] = mode
                    except NoSpeech as exc:
                        row["asr_error"] = str(exc)
                        print("本轮没有识别到完整口令。")
                    except (VoiceConnectionTimeout, RuntimeError) as exc:
                        row["asr_error"] = str(exc)
                        demo.runtime.brain.degraded = True
                        mode = "text" if demo.enable_motion else "offline_paraformer"
                        print("云端识别不可用，本次演示已切到本地。", flush=True)
                if text is None and mode == "offline_paraformer":
                    row["asr_source"] = mode
                    try:
                        text, speech_end = recognize_local(args.mic)
                        if text != "退出":
                            offline_trials += 1
                            offline_recognized += 1
                    except NoSpeech as exc:
                        offline_trials += 1
                        row["local_asr_error"] = str(exc)
                        print(f"{exc}，未执行操作。", flush=True)
                    except RuntimeError as exc:
                        row["local_asr_error"] = str(exc)
                        mode = "text"
                        print(exc, flush=True)
                        speaker.speak("语音识别暂不可用，可以输入文字继续。",
                                      cloud_deadline=time.monotonic())
                if text is None and mode == "text":
                    row["asr_source"] = mode
                    text = input("文字口令（回车跳过本轮）：").strip()
                if text and text.strip(" 。！？!?，,") in ("退出", "结束演示"):
                    break
                if text:
                    reply, info = demo.turn(text)
                    row.update(info, text=text, reply=reply)
                    if info["source"] == "local_lamp":
                        lamp_trials += 1
                        lamp_confirmed += int(info["tools_ok"])
                    print(f"[{number}/{total}] {text} → {reply}", flush=True)
                    # M0 实测从提交播放到检测到声音约 0.8 秒，再留出本地合成时间。
                    cloud_deadline = None if speech_end is None else speech_end + 1.9
                    if mode != "dashscope":
                        cloud_deadline = time.monotonic()
                    audio_start = speaker.speak(reply, cloud_deadline=cloud_deadline)
                    delay = None if speech_end is None else round((audio_start - speech_end) * 1000)
                    row.update(audio_submitted=True, speech_to_play_ms=delay, tts_source=speaker.last_source)
                    row["software_pass"] = bool(info["target"] and info["tools_ok"] and
                                                delay is not None and 0 <= delay <= 3000)
                    accepted += row["software_pass"]
            except (OSError, RuntimeError, ValueError) as exc:
                row["error"] = str(exc)
                print(f"[{number}/{total}] {exc}", flush=True)
            row.setdefault("software_pass", False)
            log.write(json.dumps(row, ensure_ascii=False) + "\n")
            log.flush()
    if lamp_trials:
        print(f"控灯指令确认 {lamp_confirmed}/{lamp_trials}。控灯口令不计入定位成功数。记录：{args.log}")
    if offline_trials:
        print(f"离线口令识别 {offline_recognized}/{offline_trials}。记录：{args.log}")
    if demo.enable_motion or (lamp_trials != total and mode == "dashscope"):
        print(f"S15 定位软件判据通过 {accepted}/{total}。实机出声和动作以现场录屏为准。记录：{args.log}")
    return 0


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except (KeyboardInterrupt, EOFError):
        raise SystemExit(130) from None
    except (OSError, RuntimeError, ValueError) as exc:
        raise SystemExit(str(exc)) from None
