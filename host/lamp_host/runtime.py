"""组合根：一条命令拉起所有模块。

    python -m lamp_host.runtime                    # 正常启动，含 :8080 调试面板
    python -m lamp_host.runtime --no-panel         # 只跑链路，不起面板
    python -m lamp_host.runtime --say "调暖一点"    # 跑一轮对话就退出，用来验证上下文链路
    python -m lamp_host.runtime --say "..." --offline   # 不连设备，纯测上下文 + 大脑

这里只做「装配」和「主循环」，不放业务逻辑。
每个模块都能单独换成假实现（StubBrain / 假 VideoSource / 不连设备），
这样 S02/S03/S04 可以互不阻塞地并行开发。

一轮对话的完整路径（也是上下文层的唯一正确用法）：

    note_utterance -> snapshot -> brain.handle -> execute -> note_action -> note_reply

少任何一步，模型下一轮就会失忆或者不知道上一步成没成。
"""
from __future__ import annotations

import argparse
import json
import os
import re
import signal
import sys
import threading
import time
from threading import Event as ThreadEvent

from .brain.brain import Plan, StubBrain, ToolCall
from .brain.context import DEFAULT_PERSONA, ContextManager
from .brain.llm import DashScopeBrain, FallbackBrain
from .config import settings
from .link.arm_usb import ARM_MOVES, UsbArm, parse_arm_motion
from .link.device_link import DeviceLink, Event as DevEvent, ReconnectingTcpTransport, SerialTransport
from .link.lamp_usb import UsbLamp, parse_lamp_command
from .video.source import RtspSource
from .voice.audio import build_audio_source
from .voice.nls import NlsClient
from .voice.paraformer import NoSpeech, VoiceConnectionTimeout, configuration as paraformer_config, recognize
from .voice.pipeline import VoicePipeline
from .world import desk_height_cm as _desk_height_cm, to_desk_z

# 需要真正下发到 ESP32 的工具。其余（vision.* / memory.*）在本地就解决了。
_DEVICE_TOOLS = {"arm.point_at", "arm.action", "arm.home", "light.set", "light.preset"}


class Runtime:
    def __init__(self, cfg: dict, with_panel: bool = True, stub_brain: bool = True,
                 connect_device: bool = True):
        self.cfg = cfg
        self._stop = ThreadEvent()
        # 语音线程和面板的 /chat 都会调 on_utterance。上下文不是线程安全的，
        # 这里必须串行，否则两句话会交错写进同一轮 history。
        self._utter_lock = threading.Lock()

        dev = cfg.get("device", {})
        # 桌面系→固件系的竖直偏移。视觉给出的 z 是"离桌面多高"，固件的 z 以肩轴为零点。
        self.desk_h = _desk_height_cm(cfg)
        self.link: DeviceLink | None = None
        if connect_device:
            serial_port = dev.get("serial_port")
            # 用可重连传输：ESP32 没上电时也允许上位机启动，控制功能稍后自愈
            transport = (SerialTransport(serial_port) if serial_port else ReconnectingTcpTransport(
                    dev.get("host", "192.168.1.23"), dev.get("port", 8266),
                    dev.get("connect_timeout_s", 3.0), dev.get("reconnect_backoff")))
            self.link = DeviceLink(
                transport,
                bounds=cfg.get("safety", {}).get("pose_bounds"),
                cmd_timeout=dev.get("cmd_timeout_s", 5.0),
                desk_height_cm=self.desk_h,
            )
            self.link.subscribe(self._on_device_event)

        cam = cfg.get("camera", {})
        self.video = RtspSource(cam.get("stream_vision", ""),
                                cam.get("transport", "tcp"),
                                cam.get("reconnect_s", 2.0))

        # ---- 上下文与大脑 ----
        bcfg = cfg.get("brain", {})
        self.ctx = ContextManager(
            persona=bcfg.get("persona") or DEFAULT_PERSONA,
            max_turns=int(bcfg.get("max_turns", 6)),
            max_chars=int(bcfg.get("max_chars", 6000)),
        )
        self.brain = FallbackBrain(
            primary=None if stub_brain else DashScopeBrain(bcfg),
            fallback=StubBrain(),
        )

        self.panel = None
        self.voice: VoicePipeline | None = None
        self._with_panel = with_panel
        self._with_voice = False          # run() 里按配置决定，--say 时不启

    # ---------------- 语音 ----------------
    def _build_voice(self) -> VoicePipeline | None:
        """只有配了 NLS appkey 才开语音；配不全就当没有，不影响其它功能。"""
        vcfg = self.cfg.get("voice", {}) or {}
        if vcfg.get("asr_provider") == "paraformer":
            print("[voice] asr_provider=paraformer 只用于 --voice-demo，主线语音仍走 NLS")
        if not vcfg.get("appkey"):
            print("[voice] 未配置 voice.appkey，语音功能关闭（其余功能正常）")
            return None
        try:
            camera_url = (self.cfg.get("camera") or {}).get("stream_vision", "")
            audio = build_audio_source(self.cfg.get("audio") or {}, camera_url)
        except Exception as exc:
            print(f"[voice] 音频源打不开，语音功能关闭：{exc}")
            return None

        client = NlsClient(vcfg)
        return VoicePipeline(
            audio, client, client, self.on_utterance,
            vad_threshold=float(vcfg.get("vad_threshold", 0.02)),
            silence_ms=int(vcfg.get("silence_ms", 700)),
            speak_reply=bool(vcfg.get("speak_reply", True)),
        )

    # ---------------- 设备事件 → 世界状态 ----------------
    def _on_device_event(self, ev: DevEvent) -> None:
        # 事件既进上下文（模型下一轮要知道刚才发生了什么），也进面板（S04）
        args = list(ev.args or [])
        if ev.name == "arm.arrived" and len(args) >= 4:
            # 固件报的是自己的坐标系（z 以肩轴为零点），进上下文前统一换成桌面系，
            # 否则模型会看到"灯头在 z=-12"，而物品在 z=+9，两个数没法比较。
            try:
                args[2] = "%.1f" % to_desk_z(float(args[2]), self.desk_h)
            except (TypeError, ValueError):
                pass
        self.ctx.note_event(ev.name, args)
        print(f"[evt] {ev.name} {args}")

    # ---------------- 工具落地 ----------------
    def _find_object(self, name: str) -> dict | None:
        name = (name or "").strip().lower()
        for o in self.ctx.state.objects:
            n = str(o.get("name", "")).lower()
            if n and (name in n or n in name):
                return o
        return None

    def _dispatch(self, name: str, a: dict) -> tuple[bool, str]:
        """返回 (成功与否, 一句话结果)。结果会回填进上下文给模型看。"""
        if name == "vision.find":
            item = a.get("item", "")
            # 「没接线」和「没看到」必须分开报。混成一句的话，模型会照实转述成
            # "桌上没有杯子"——而杯子就在桌上，只是视觉没接进主循环。日志里
            # 那句 "✗ vision.find: 画面里没有 杯子" 看着完全合理，最难查。
            if not self.ctx.vision_ready:
                return False, "视觉未接入，无法查询物品位置（不是没看到，是没接线）"
            hit = self._find_object(item)
            if not hit:
                return False, f"画面里没有 {item}"
            if hit.get("x") is None or hit.get("valid") is False:
                return False, f"看到 {item} 了，但点云不足，算不出坐标"
            return True, "在 (%.0f, %.0f, %.0f)" % (hit.get("x", 0), hit.get("y", 0),
                                                    hit.get("z", 0))

        if name == "vision.describe":
            return True, self.ctx.state.to_line()

        if name == "memory.recall":
            v = self.ctx.recall(a.get("key", ""))
            return bool(v), (v or "没有记过这件事")

        # 白名单之外的必须在离线判断之前拒掉，否则离线时任何拼错的工具都"成功"
        if name not in _DEVICE_TOOLS:
            return False, "未知工具"

        if self.link is None:
            return True, "离线模式，未下发到设备"

        if name == "arm.point_at":
            target = a.get("target")
            axes = ("x", "y", "z")
            if not any(axis in a for axis in axes) and target:
                if not self.ctx.vision_ready:
                    return False, "视觉未接入，无法按物品名定位；请给完整的 x、y、z 坐标"
                hit = self._find_object(target)
                if not hit:
                    return False, f"没看到 {target}，先让视觉找一下"
                a = {**a, **{axis: hit[axis] for axis in axes if axis in hit}}
            if not all(axis in a for axis in axes):
                return False, "需要完整的 x、y、z 坐标"
            self.link.pose(a["x"], a["y"], a["z"], a.get("pitch", -40))
        elif name == "arm.action":
            self.link.action(a["name"])
        elif name == "arm.home":
            self.link.mode("idle")
        elif name == "light.set":
            self.link.light(a.get("brightness", 60), a.get("cct", 50))
        elif name == "light.preset":
            self._apply_preset(a.get("name", "neutral"))
        return self.link.last_ok, "设备已确认" if self.link.last_ok else "设备拒绝或未确认"

    def _apply_preset(self, name: str) -> None:
        # 与固件 lib/core/LightPreset.h 保持同一张表
        presets = {"night": (15, 20), "warm": (50, 25), "neutral": (60, 50),
                   "focus": (90, 70), "alert": (85, 30)}
        bri, cct = presets.get(name, presets["neutral"])
        if self.link is not None:
            self.link.light(bri, cct)

    def execute(self, plan: Plan) -> list[str]:
        """把 Brain 给出的 Plan 落到设备上。单个工具失败不能拖垮整轮。"""
        notes: list[str] = []
        for call in plan.calls:
            try:
                ok, detail = self._dispatch(call.name, call.args)
            except Exception as exc:              # 越界、断连、参数缺失都走这里
                ok, detail = False, str(exc)
                print(f"[warn] {call.name} 失败: {exc}")
            self.ctx.note_action(call.name, call.args, ok, detail)
            notes.append(("✓ " if ok else "✗ ") + f"{call.name}: {detail}")
        return notes

    # ---------------- 一轮对话 ----------------
    def on_utterance(self, text: str) -> Plan:
        """语音、面板输入、命令行 --say 都走这一个入口。

        先记录用户输入和取快照，再问模型；先执行再记回复，
        这样模型下一轮能看到工具到底成没成，而回复本身保持模型原话。

        锁：面板 /chat 和语音线程可能同时进来，整轮必须串行，
        否则两句话会交错写进同一轮 history，模型看到的世界就乱了。
        """
        with self._utter_lock:
            self.ctx.note_utterance(text)
            plan = self.brain.handle(text, self.ctx.snapshot(text))
            self.execute(plan)
            if plan.reply:
                self.ctx.note_reply(plan.reply)
            return plan

    def lamp_demo(self, lamp: UsbLamp, text: str | None, microphone: int | None,
                  no_voice: bool = False) -> dict:
        brightness, warmth = lamp.prepare()
        if text is None and no_voice:
            return {"result": "lamp_state", "brightness": brightness, "warmth": warmth}
        if text is not None:
            return self._lamp_demo_utterance(lamp, text, time.monotonic())
        with recognize(paraformer_config(), microphone) as (phrase, ready_at, speech_end):
            return self._lamp_demo_utterance(lamp, phrase, ready_at, speech_end)

    def _lamp_demo_utterance(self, lamp, text, ready_at, speech_end=None) -> dict:
        return self.lamp_action(lamp, parse_lamp_command(text), text, ready_at, speech_end)

    def lamp_action(self, lamp, args, text, ready_at, speech_end=None) -> dict:
        self.ctx.note_utterance(text)
        plan = Plan(calls=[ToolCall("light.set", args)])
        call = plan.calls[0]
        origin = ready_at if speech_end is None else speech_end
        try:
            brightness, warmth = lamp.adjust(call.args, deadline=origin + 2)
        except (OSError, RuntimeError) as exc:
            self.ctx.note_action(call.name, call.args, False, str(exc))
            raise
        finished = time.monotonic()
        self.ctx.note_action(call.name, call.args, True, f"亮度 {brightness}，冷暖 {warmth}")
        row = {"text": text, "result": "lamp_ack", "brightness": brightness, "warmth": warmth,
               "host_ms": round((finished - ready_at) * 1000, 1)}
        if "mode" in call.args:
            row["mode"] = call.args["mode"]
        if speech_end is not None:
            row["speech_end_to_lamp_ack_estimate_ms"] = round((finished - speech_end) * 1000, 1)
        return row

    def arm_demo(self, arm: UsbArm, text: str | None, microphone: int | None,
                 read_only: bool = False, enable_motion: bool = False) -> dict:
        pose, positions = arm.check()
        if text is None and read_only:
            return {"result": "arm_ready", "pose": pose, "servos": positions}
        if text is not None:
            return self._arm_demo_utterance(arm, text, time.monotonic(), None, enable_motion)
        with recognize(paraformer_config(), microphone) as (phrase, ready_at, speech_end):
            return self._arm_demo_utterance(arm, phrase, ready_at, speech_end, enable_motion)

    def _arm_demo_utterance(self, arm, text, ready_at, speech_end, enable_motion) -> dict:
        return self.arm_action(arm, parse_arm_motion(text), text, ready_at, speech_end, enable_motion)

    def arm_action(self, arm, move, text, ready_at, speech_end=None, enable_motion=False) -> dict:
        yaw, height, pitch = ARM_MOVES[move]
        row = {"text": text, "move": move, "height_step_cm": height,
               "yaw_step_deg": yaw, "pitch_step_deg": pitch, "result": "parsed"}
        self.ctx.note_utterance(text)
        if not enable_motion:
            return row
        origin = ready_at if speech_end is None else speech_end
        try:
            if move in ("up", "down"):
                sent, accepted, observed = arm.step_height(height, origin + 2)
            else:
                sent, accepted, observed = arm.move_step(move, origin + 2)
        except (OSError, RuntimeError) as exc:
            self.ctx.note_action("arm.move_step", {"direction": move}, False, str(exc))
            raise
        ok = observed is not None
        self.ctx.note_action("arm.move_step", {"direction": move}, ok,
                             "舵机回读已变化" if ok else "主控确认，未检测到舵机位移")
        row.update(result="arm_motion_observed" if ok else "arm_motion_unverified",
                   host_ms=round((sent - ready_at) * 1000, 1),
                   arm_ack_ms=round((accepted - origin) * 1000, 1))
        if ok and speech_end is not None:
            row["speech_end_to_arm_motion_estimate_ms"] = round((observed - speech_end) * 1000, 1)
        return row

    def usb_demo_check(self, lamp: UsbLamp, arm: UsbArm) -> dict:
        result = {}
        try:
            brightness, warmth = lamp.prepare()
            result["lamp"] = {"brightness": brightness, "warmth": warmth}
        except (OSError, RuntimeError) as exc:
            result["lamp"] = {"error": str(exc)}
        try:
            pose, positions = arm.check()
            result["arm"] = {"pose": pose, "servos": positions}
        except (OSError, RuntimeError) as exc:
            result["arm"] = {"error": str(exc)}
        return result

    def usb_demo_utterance(self, lamp: UsbLamp, arm: UsbArm, text,
                           ready_at, speech_end, enable_motion: bool) -> dict:
        try:
            args = parse_lamp_command(text)
        except ValueError:
            try:
                move = parse_arm_motion(text)
            except ValueError:
                raise ValueError("每次说一条控灯或机械臂口令，例如「台灯换暖光」或「机械臂向左上方抬一点」") from None
            return {"device": "arm", **self.arm_action(arm, move, text, ready_at, speech_end, enable_motion)}
        if lamp.port is None:
            lamp.prepare()
        return {"device": "lamp", **self.lamp_action(lamp, args, text, ready_at, speech_end)}

    def usb_voice_demo(self, lamp: UsbLamp, arm: UsbArm, microphone: int | None,
                       enable_motion: bool):
        config = paraformer_config()
        reconnects = 0
        while True:
            try:
                with recognize(config, microphone, manual_submit=False) as (text, ready_at, speech_end):
                    reconnects = 0
                    if re.fullmatch(r"\s*(?:结束|退出)演示[。！!\s]*", text):
                        return
                    try:
                        row = self.usb_demo_utterance(lamp, arm, text, ready_at, speech_end, enable_motion)
                    except (OSError, RuntimeError, ValueError) as exc:
                        row = {"text": text, "result": "failed", "error": str(exc)}
                    print(json.dumps(row, ensure_ascii=False), flush=True)
            except NoSpeech:
                reconnects = 0
            except VoiceConnectionTimeout:
                if reconnects == 2:
                    raise VoiceConnectionTimeout("连续三次连接百炼语音超时，请稍后再启动") from None
                reconnects += 1
                print(f"百炼语音超时，正在重新连接（{reconnects}/2）", flush=True)
                time.sleep(0.5)

    # ---------------- 主循环 ----------------
    def run(self) -> None:
        if self.video.url:
            self.video.open()
        if self._with_voice:
            self.voice = self._build_voice()
            if self.voice is not None:
                self.voice.start()
        if self._with_panel:
            self._start_panel()
        print("[rt] 已启动，Ctrl+C 退出")
        try:
            while not self._stop.is_set():
                if self.link is not None:
                    self.link.poll(0.05)
                frame = self.video.read(0.0)
                if frame is None:
                    # read(0) 立即返回。离线或摄像头未接通时没有 poll() 帮忙让出 CPU，
                    # 不睡这一下主循环会空转到满核。
                    time.sleep(0.01)
                    continue
                # TODO(S02): frame -> 检测 -> ctx.set_objects() + link.event(...)
        finally:
            self.shutdown()

    def _start_panel(self) -> None:
        """S04 挂载点：面板起不来不能拖垮整条链路（--no-panel 仍可演示）。"""
        try:
            from .panel.app import start_panel
            self.panel = start_panel(self, self.cfg)
        except Exception as exc:
            self.panel = None
            print(f"[panel] 启动失败，跳过面板（其它功能不受影响）：{exc}")

    def stop(self) -> None:
        self._stop.set()

    def shutdown(self) -> None:
        if self.panel is not None:
            try:
                self.panel.stop()
            except Exception:
                pass
            self.panel = None
        if self.voice is not None:
            self.voice.stop()
        if self.link is not None:
            try:
                self.link.stop()
            except Exception:
                pass
            self.link.close()
        self.video.close()


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--cfg", default=None, help="配置文件路径")
    ap.add_argument("--no-panel", action="store_true")
    ap.add_argument("--real-brain", action="store_true", help="用云端 LLM 而不是 Stub")
    ap.add_argument("--offline", action="store_true", help="不连 ESP32，只跑上下文与大脑")
    ap.add_argument("--no-voice", action="store_true", help="不开麦克风（默认配了 appkey 就开）")
    ap.add_argument("--say", default=None, help="说一句话，跑完一轮就退出（验证上下文链路）")
    ap.add_argument("--dump", action="store_true", help="把组装好的 messages 打出来")
    demo = ap.add_mutually_exclusive_group()
    demo.add_argument("--lamp-demo", action="store_true", help="用百炼语音控制 USB 灯板，一次一条")
    demo.add_argument("--arm-demo", action="store_true", help="USB 机械臂的一次性升降演示")
    demo.add_argument("--voice-demo", action="store_true", help="同一语音窗口交替控制灯板和机械臂")
    ap.add_argument("--lamp-port", default=os.environ.get("LAMP_DEMO_PORT", "COM7"),
                    help="演示灯板的 USB 串口（默认读 LAMP_DEMO_PORT，再退回 COM7）")
    ap.add_argument("--arm-port", default=os.environ.get("ARM_DEMO_PORT", "COM8"),
                    help="演示机械臂的 USB 串口（默认读 ARM_DEMO_PORT，再退回 COM8）")
    ap.add_argument("--enable-arm-motion", action="store_true", help="允许本轮执行一次机械臂动作")
    ap.add_argument("--mic", type=int, help="演示使用的 sounddevice 输入设备编号")
    a = ap.parse_args(argv)

    if a.enable_arm_motion and (not (a.arm_demo or a.voice_demo) or (a.no_voice and not a.say)):
        ap.error("--enable-arm-motion 仅适用于带口令的机械臂或联合演示")

    if a.voice_demo:
        if a.real_brain or a.offline or a.lamp_port.upper() == a.arm_port.upper():
            ap.error("--voice-demo 使用本地解析，灯板和机械臂须用不同串口")
        lamp, arm = UsbLamp(a.lamp_port), UsbArm(a.arm_port)
        rt = Runtime({}, with_panel=False, connect_device=False)
        try:
            state = rt.usb_demo_check(lamp, arm)
            print(json.dumps({"result": "devices_checked", **state}, ensure_ascii=False), flush=True)
            if a.say is not None:
                row = rt.usb_demo_utterance(lamp, arm, a.say, time.monotonic(), None, a.enable_arm_motion)
                print(json.dumps(row, ensure_ascii=False), flush=True)
                return int(row["result"] == "arm_motion_unverified")
            if a.no_voice:
                return int(any("error" in info for info in state.values()))
            print("正在连接百炼。看到「请说一句中文口令」后再开始。说「结束演示」或按 Ctrl+C 退出。", flush=True)
            rt.usb_voice_demo(lamp, arm, a.mic, a.enable_arm_motion)
            return 0
        except KeyboardInterrupt:
            return 0
        except (RuntimeError, OSError, ValueError, ImportError) as exc:
            print(json.dumps({"result": "failed", "error": str(exc)}, ensure_ascii=False), flush=True)
            return 1
        finally:
            lamp.close()
            arm.close()

    if a.arm_demo:
        if a.real_brain or a.offline:
            ap.error("--arm-demo 使用本地升降指令和 USB 机械臂")
        arm = UsbArm(a.arm_port)
        rt = Runtime({}, with_panel=False, connect_device=False)
        try:
            result = rt.arm_demo(arm, a.say, a.mic, a.no_voice, a.enable_arm_motion)
            print(json.dumps(result, ensure_ascii=False), flush=True)
            return int(result["result"] == "arm_motion_unverified")
        except (RuntimeError, OSError, ValueError, ImportError) as exc:
            print(json.dumps({"result": "failed", "error": str(exc)}, ensure_ascii=False), flush=True)
            return 1
        finally:
            arm.close()

    if a.lamp_demo:
        if a.real_brain or a.offline:
            ap.error("--lamp-demo 使用本地控灯指令和 USB 灯板")
        lamp = UsbLamp(a.lamp_port)
        rt = Runtime({}, with_panel=False, connect_device=False)
        try:
            result = rt.lamp_demo(lamp, a.say, a.mic, a.no_voice)
            print(json.dumps(result, ensure_ascii=False), flush=True)
            return 0
        except (RuntimeError, OSError, ValueError, ImportError) as exc:
            print(json.dumps({"result": "failed", "error": str(exc)}, ensure_ascii=False), flush=True)
            return 1
        finally:
            lamp.close()

    cfg = settings.load(a.cfg)
    rt = Runtime(cfg, with_panel=not a.no_panel and not a.say,
                 stub_brain=not a.real_brain, connect_device=not a.offline)
    rt._with_voice = not a.say and not a.no_voice

    if a.say:
        if a.dump:
            print(json.dumps(rt.ctx.messages(a.say), ensure_ascii=False, indent=2))
        plan = rt.on_utterance(a.say)
        print(f"[brain] {plan.reply or '（无回复）'}  confidence={plan.confidence:.2f}")
        print(f"[ctx] {rt.ctx.stats()}")
        rt.shutdown()
        return 0

    signal.signal(signal.SIGINT, lambda *_: rt.stop())
    rt.run()
    return 0


if __name__ == "__main__":
    sys.exit(main())
