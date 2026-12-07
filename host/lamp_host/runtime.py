"""组合根：一条命令拉起所有模块。

    python -m lamp_host.runtime                    # 正常启动（面板未实现时等同 --no-panel）
    python -m lamp_host.runtime --no-panel         # 只跑链路
    python -m lamp_host.runtime --say "调暖一点"    # 跑一轮对话就退出，用来验证上下文链路
    python -m lamp_host.runtime --say "..." --offline   # 不连设备，纯测上下文 + 大脑

这里只做「装配」和「主循环」，不放业务逻辑。
每个模块都能单独换成假实现（StubBrain / 假 VideoSource / 不连设备），
这样 S02/S03/S04 可以互不阻塞地并行开发。

一轮对话的完整路径（也是上下文层的唯一正确用法）：

    note_utterance -> snapshot -> brain.handle -> note_reply -> execute -> note_action

少任何一步，模型下一轮就会失忆或者不知道上一步成没成。
"""
from __future__ import annotations

import argparse
import signal
import sys
import time
from threading import Event as ThreadEvent

from .brain.brain import Plan, StubBrain
from .brain.context import DEFAULT_PERSONA, ContextManager
from .brain.llm import DashScopeBrain, FallbackBrain
from .config import settings
from .link.device_link import DeviceLink, Event as DevEvent, ReconnectingTcpTransport
from .video.source import RtspSource
from .voice.audio import build_audio_source
from .voice.nls import NlsClient
from .voice.pipeline import VoicePipeline

# 需要真正下发到 ESP32 的工具。其余（vision.* / memory.*）在本地就解决了。
_DEVICE_TOOLS = {"arm.point_at", "arm.action", "arm.home", "light.set", "light.preset"}


class Runtime:
    def __init__(self, cfg: dict, with_panel: bool = True, stub_brain: bool = True,
                 connect_device: bool = True):
        self.cfg = cfg
        self._stop = ThreadEvent()

        dev = cfg.get("device", {})
        self.link: DeviceLink | None = None
        if connect_device:
            # 用可重连传输：ESP32 没上电时也允许上位机启动，控制功能稍后自愈
            self.link = DeviceLink(
                ReconnectingTcpTransport(
                    dev.get("host", "192.168.1.23"), dev.get("port", 8266),
                    dev.get("connect_timeout_s", 3.0), dev.get("reconnect_backoff")),
                bounds=cfg.get("safety", {}).get("pose_bounds"),
                cmd_timeout=dev.get("cmd_timeout_s", 5.0),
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
        self.ctx.note_event(ev.name, ev.args)
        print(f"[evt] {ev.name} {ev.args}")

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
            hit = self._find_object(a.get("item", ""))
            if not hit:
                return False, f"画面里没有 {a.get('item', '')}"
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
                hit = self._find_object(target)
                if not hit:
                    return False, f"没看到 {target}，先让视觉找一下"
                a = {**a, **{axis: hit[axis] for axis in axes if axis in hit}}
            if not all(axis in a for axis in axes):
                return False, "需要完整的 x、y、z 坐标"
            self.link.pose(a["x"], a["y"], a["z"], a.get("pitch", -40))
            return self.link.last_ok, "已下发"

        if name == "arm.action":
            self.link.action(a["name"])
            return self.link.last_ok, "已下发"

        if name == "arm.home":
            self.link.mode("idle")
            return self.link.last_ok, "已回待机"

        if name == "light.set":
            self.link.light(a.get("brightness", 60), a.get("cct", 50))
            return self.link.last_ok, "已下发"

        if name == "light.preset":
            self._apply_preset(a.get("name", "neutral"))
            return self.link.last_ok, "已下发"

        return False, "未知工具"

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

        顺序不能变：先把用户话记进上下文，再取快照，再问模型，
        再记回复，最后执行并回填工具结果。
        """
        self.ctx.note_utterance(text)
        plan = self.brain.handle(text, self.ctx.snapshot(text))
        if plan.reply:
            self.ctx.note_reply(plan.reply)
        self.execute(plan)
        return plan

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
                    continue
                # TODO(S02): frame -> 检测 -> ctx.set_objects() + link.event(...)
        finally:
            self.shutdown()

    def _start_panel(self) -> None:
        # TODO(S04): FastAPI + WebSocket，订阅 self.video 与 self.link，并把 on_utterance 挂到 /chat
        print("[rt] 面板模块尚未实现，跳过")

    def stop(self) -> None:
        self._stop.set()

    def shutdown(self) -> None:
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
    a = ap.parse_args(argv)

    cfg = settings.load(a.cfg)
    rt = Runtime(cfg, with_panel=not a.no_panel and not a.say,
                 stub_brain=not a.real_brain, connect_device=not a.offline)
    rt._with_voice = not a.say and not a.no_voice

    if a.say:
        if a.dump:
            import json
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
