"""桌面台灯运行时。云端结构化决策和面板手动控制共用同一条执行链。"""
from __future__ import annotations

import argparse
import json
import math
import os
import signal
import sys
import threading
import time
from pathlib import Path
from threading import Event as ThreadEvent

from .aim import item_point, plan_pose
from .perception import Perception
from .brain.agent import CloudAgent
from . import behavior
from .brain.brain import ARM_ACTIONS, Plan, brain_status
from .brain.context import ContextManager
from .config import settings
from .link.device_link import DeviceLink, Event as DevEvent, ReconnectingTcpTransport, SerialTransport
from .tracking import Tracker
from .vision.memory import EXCLUDED
from .video.source import FileFrameSource, RtspSource
from .vision.statefile import read_detections
from .voice.bailian_pipeline import BailianVoicePipeline
from .voice.paraformer import STREAMING, configuration as paraformer_config
from .world import ArmGeometry

# 需要真正下发到 ESP32 的工具。其余工具由上位机处理。
_DEVICE_TOOLS = {"arm.nudge_spot","arm.center_spot","arm.focus","arm.wait","arm.stop","arm.preset","arm.point_at", "arm.action", "arm.home", "light.set"}


class Runtime:
    def __init__(self, cfg: dict, with_panel: bool = True, manual_only: bool | None = None,
                 connect_device: bool = True):
        self.cfg = cfg
        self._stop = ThreadEvent()
        self.tracking = Tracker(self)
        # 语音线程和面板的 /chat 都会调 on_utterance。上下文不是线程安全的，
        # 这里必须串行，否则两句话会交错写进同一轮 history。
        self._utter_lock = threading.Lock()
        # 每一轮对话结束后的观察者（面板用来把语音轮次也显示到对话/日志里）。
        self._turn_listeners: list = []

        dev = cfg.get("device", {})
        self.geometry = ArmGeometry.from_config(cfg)
        self.desk_h = self.geometry.h
        # 先按光轴和逆运动学求可行灯头位姿（DeviceLink.pose 仍保留严格校验作为最后一道保险）。
        self.pose_bounds = (cfg.get("safety") or {}).get("pose_bounds") or {}
        self.link: DeviceLink | None = None
        # 配置文件的目录基准（host/）：视觉状态、面板帧、标定文件等相对路径都从这解析
        cfg_path = Path(cfg.get("_path") or settings.DEFAULT_PATH)
        self.host_dir = cfg_path.resolve().parent.parent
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
                geometry=self.geometry,
            )
            self.link.subscribe(self._on_device_event)

        cam = cfg.get("camera", {})
        vcfg = cfg.get("vision", {}) or {}

        def _host_path(value: str | os.PathLike) -> Path:
            p = Path(value)
            return p if p.is_absolute() else self.host_dir / p

        # 视觉进程（vision.demo / launcher 拉起的子进程）把最新一帧写进 state 文件，
        # 这里只负责轮询它、把物品同步进世界状态。相对路径按 host 目录解析。
        self.vision_state = _host_path(vcfg.get("state") or "runs/state.json")
        self.vision_frame = _host_path(vcfg.get("frame") or "runs/frame.jpg")

        # 面板/主循环的视频源：默认读视觉进程写出的 runs/frame.jpg（同一个 Astra 不能被
        # 两个进程同时打开）；旧网络摄像头方案（RTSP）仅在 camera.source=rtsp 时启用。
        source = str(cam.get("source") or "").lower()
        if source == "rtsp":
            self.video = RtspSource(cam.get("stream_vision", ""),
                                    cam.get("transport", "tcp"),
                                    cam.get("reconnect_s", 2.0))
        else:
            self.video = FileFrameSource(str(self.vision_frame))

        # ---- 上下文与大脑 ----
        bcfg = cfg.get("brain", {})
        self.ctx = ContextManager()
        if manual_only is None:
            manual_only = not connect_device
        self.brain = None if manual_only else CloudAgent(bcfg)
        self.senses = Perception(cfg.get("reminders",{}))
        self.last_expression = -1000.0
        self.notice_busy = False
        self.selected_presets = {}
        self._capture = threading.Lock()
        self._vision_lock = threading.Lock()
        self.panel = None
        self.voice: BailianVoicePipeline | None = None
        self._voice_lock = threading.Lock()
        self._with_panel = with_panel
        self._with_voice = False          # run() 里按配置决定，--say 时不启

    # ---------------- 语音 ----------------
    def _voice_hotwords(self):
        from .voice.hotwords import vocabulary
        from .brain.agent import LABELS, library
        items = read_detections(self.vision_state, frame={}) or []
        names = [o["name"] for o in items if o.get("status") not in ("missing", "occluded")
                 and o["name"] not in ("人", "person", "手", "hand")]
        labels = list(LABELS.values())
        for preset in library().values():
            labels.extend((preset["label"], preset["name"]))
        return vocabulary(names, labels)

    def _asr_event(self, model, count, silence, reason):
        msg = f"语音识别 {model}，断句 {silence}ms，即时热词 {count} 个"
        if reason:
            msg += f"（主模型启动失败，已回退，{reason}）"
        if self.panel:
            self.panel.hub.log("ASR", msg, level="warn" if reason else "info")
        else:
            print(f"[ASR] {msg}", flush=True)

    def _build_voice(self) -> BailianVoicePipeline | None:
        """百炼流式语音。Qwen Audio 3.1 听写 + CosyVoice/Windows 播报。

        只要本机能取到百炼 DashScope 密钥（环境变量 DASHSCOPE_API_KEY 或
        %LOCALAPPDATA%\\S03_VoiceControl\\dashscope.key）且麦克风可用就开；
        条件不满足就关闭语音，不影响其它功能。
        """
        vcfg = self.cfg.get("voice", {}) or {}
        self.voice_start_error = ""
        try:
            config = paraformer_config()
        except RuntimeError as exc:
            self.voice_start_error = str(exc)
            print(f"[voice] {exc}；语音功能关闭（其余功能正常）")
            return None
        try:
            import sounddevice
            audio_cfg = self.cfg.get("audio", {}) or {}
            mic = vcfg.get("mic") if vcfg.get("mic") is not None else audio_cfg.get("usb_device")
            if isinstance(mic, str) and mic.strip().isdigit():
                mic = int(mic.strip())
            sounddevice.check_input_settings(device=mic, channels=1, dtype="int16", samplerate=16000)
        except Exception as exc:
            self.voice_start_error = f"打不开麦克风：{exc}"
            print(f"[voice] 打不开麦克风（{exc}），语音功能关闭（其余功能正常）")
            return None
        asr_kwargs = dict(model=vcfg.get("asr_model", STREAMING),
                          hotwords=self._voice_hotwords, on_model=self._asr_event)
        if vcfg.get("vocabulary_id"):
            asr_kwargs["vocabulary_id"] = str(vcfg["vocabulary_id"])
        asr_kwargs["max_sentence_silence"] = int(vcfg.get("max_sentence_silence") or 1500)
        return BailianVoicePipeline(
            config, self.on_voice_utterance,
            microphone=mic,
            speak_reply=bool(vcfg.get("speak_reply", True)),
            natural_tts=bool(vcfg.get("natural_tts", True)),
            asr_kwargs=asr_kwargs,
        )

    def subscribe_turn(self, callback) -> None:
        """每轮对话（面板输入或语音）结束后回调一次，参数是一条 turn 字典。"""
        if callback not in self._turn_listeners:
            self._turn_listeners.append(callback)

    def unsubscribe_turn(self, callback) -> None:
        try:
            self._turn_listeners.remove(callback)
        except ValueError:
            pass

    def on_voice_utterance(self, text: str) -> Plan:
        """语音线程入口：和面板 /chat 走同一个 on_utterance，只是带上来源标记。"""
        return self.on_utterance(text, source="voice")

    def listen_once(self) -> dict:
        """面板点一下麦克风才录一句（按需录音，不再常开麦克风）。

        不阻塞主循环：面板接口在后台线程里调用，这里只做一次听写 → 决策 → 播报。
        """
        if not self._with_voice:
            return {"ok": False, "error": "语音未开启（启动时用了 --no-voice 或 --say）"}
        with self._voice_lock:
            if self.voice is None:
                self.voice = self._build_voice()
            voice = self.voice
        if voice is None:
            return {"ok": False, "error": "语音不可用：麦克风或百炼密钥没有配好"}
        if self.notice_busy or not self._capture.acquire(False):
            return {"ok":False,"error":"麦克风忙"}
        try:
            return voice.listen_once()
        finally:
            self._capture.release()

    def set_continuous(self, enabled):
        if not self.voice:
            return {"ok":False,"error":"语音服务不可用"}
        if (enabled and self.notice_busy) or not self._capture.acquire(False):
            return {"ok":False,"error":"请先结束单次录音"}
        try:
            if enabled:
                self.voice.start()
            else:
                self.voice.stop()
            running = bool(self.voice._thread and self.voice._thread.is_alive())
            return {"ok":running==enabled,"running":running,"error":"" if running==enabled else "语音正在收尾"}
        finally:
            self._capture.release()

    def cancel_listen(self) -> dict:
        voice = self.voice
        if voice is not None and hasattr(voice, "cancel_listen"):
            voice.cancel_listen()
        return {"ok": True}

    # ---------------- 设备事件 → 世界状态 ----------------
    def _on_device_event(self, ev: DevEvent) -> None:
        # 事件既进上下文（模型下一轮要知道刚才发生了什么），也进面板（S04）
        args = list(ev.args or [])
        if ev.name == "arm.arrived":
            t = self.tracking.target
            if t and t.state == "等待机械臂空闲":
                t.next_check = 0
        if ev.name in ("arm.arrived", "arm.synced") and len(args) >= 4:
            try:
                args[:4] = self.geometry.event_pose(args)
            except (TypeError, ValueError):
                args = []  # 无法换算时不把 W 坐标写入桌面上下文
        self.ctx.note_event(ev.name, args)
        print(f"[evt] {ev.name} {args}")

    # ---------------- 视觉状态接入 ----------------
    def refresh_vision(self) -> bool:
        """把视觉进程写出的 state 文件同步进世界状态（每轮对话前调用）。

        文件不存在 / 过期（>2.5s）/ 视觉进程退出时清空物品并置回「未接入」，
        免得模型拿着几秒前的旧坐标去照准。返回当前是否有最新视觉数据。
        """
        with self._vision_lock:
            return self._refresh_frame()

    def _refresh_frame(self):
        frame = {}
        objects = read_detections(self.vision_state, frame=frame)
        self.senses.update(frame)
        self.ctx.update_world(posture=(frame.get("pose") or {}).get("status","unknown"))
        if objects is None:
            self.ctx.clear_objects()
            return False
        self.ctx.set_objects(objects)
        return True

    # ---------------- 工具落地 ----------------
    def _find_object(self, name: str) -> dict | None:
        name = (name or "").strip().lower()
        if not name:
            return None
        screens = {"屏幕", "电脑屏幕", "显示屏", "显示器", "电视", "monitor", "tv"}
        for o in self.ctx.state.objects:
            n = str(o.get("name", "")).lower()
            if n and (name in n or n in name or (name in screens and n in screens)):
                return o
        return None

    @staticmethod
    def _approx_hit(x: float, y: float, z: float, objects: list[dict],
                    tol_cm: float = 2.0) -> dict | None:
        """显式坐标是否恰好落在某个「近似坐标」物品上（模型照抄了未标定坐标）。"""
        for o in objects:
            if not o.get("approx") or o.get("valid") is False:
                continue
            try:
                if all(abs(float(o[a]) - v) <= tol_cm for a, v in zip("xyz", (x, y, z))):
                    return o
            except (KeyError, TypeError, ValueError):
                continue
        return None

    def _arm_bus_ready(self) -> tuple[bool, str]:
        """下发机械臂运动前确认舵机总线有回包，避免供电掉线时软位姿假装"已到位"。"""
        fn = getattr(self.link, "servo_bus_alive", None)
        if not callable(fn):
            return True, ""
        try:
            ok, detail = fn()
            return bool(ok), str(detail or "")
        except Exception as exc:
            return False, f"舵机检查失败：{exc}"

    def _dispatch(self, name: str, a: dict) -> tuple[bool, str]:
        """返回执行状态和本地详细信息。云端回执只接收过滤后的执行结果。"""
        if name == "tracking.stop":
            return self.tracking.stop()
        if name=="reminder.set":
            self.senses.enabled = a["enabled"]
            self.senses.paused_until = time.time()+60*a["minutes"]
            return True,"提醒设置已更新"
        if name not in _DEVICE_TOOLS:
            return False, "未知工具"

        if self.link is None:
            return False, "离线模式，未下发到设备"

        if name == "arm.stop":
            self.tracking.stop()
            self.link.stop()
            return self.link.last_ok,"急停已确认" if self.link.last_ok else "急停未确认"
        if name == "arm.wait":
            behavior.delay(self.link,a["ms"]/1000)
            return True,"等待结束"
        if name in ("arm.nudge_spot", "arm.center_spot"):
            return self.tracking.nudge(a, center=name == "arm.center_spot")
        if name == "arm.focus":
            result = behavior.set_focus(self.link, a["value"])
            if result[0]:
                self.tracking.manual_focus()
            return result
        if name == "arm.preset":
            return behavior.play(self,a["id"])
        if name == "arm.point_at":
            generation = a.get("_generation", self.tracking.generation)
            hit = None
            target = a.get("target")
            if target and target.lower() in EXCLUDED:
                return False, "不能跟踪人体照射"
            remembered = False
            bus_checked = False
            axes = ("x", "y", "z")
            if not any(axis in a for axis in axes) and target:
                if not self.ctx.vision_ready:
                    return False, "视觉未接入，无法按物品名定位；请给完整的 x、y、z 坐标"
                if "object_id" in a:
                    # 总线检查可能阻塞，检查后再取最新位置，避免云端或硬件延迟造成误照。
                    ready, why = self._arm_bus_ready()
                    if not ready:
                        return False, why
                    bus_checked = True
                    deadline = time.monotonic() + 1.2
                    while True:
                        self.refresh_vision()
                        hit = next((o for o in self.ctx.state.objects
                                    if o.get("id") == a["object_id"] and o["name"] == target), None)
                        if hit and hit.get("motion_xyz"):
                            # 已经连续三帧确认方向的移动目标也能启动跟踪，不修改记忆中的稳定点。
                            hit = dict(hit, **dict(zip(axes, hit["motion_xyz"])), valid=True, stable=True)
                            break
                        if not hit or hit.get("status") not in ("new", "moving"):
                            break
                        if time.monotonic() >= deadline or self._stop.wait(.08):
                            return False, f"{target} 位置尚未稳定，未执行照射"
                else:
                    hit = self._find_object(target)
                if not hit:
                    return False, f"没看到 {target}，先让视觉找一下"
                if hit.get("stable") is False:
                    return False, f"{target} 位置尚未稳定，未执行照射"
                if hit.get("valid") is False or hit.get("x") is None:
                    return False, f"看到 {target} 了，但点云不足，算不出可靠坐标"
                if hit.get("approx"):
                    return False, f"{target} 目前只有未标定的近似坐标，不能用于照射"
                remembered = hit.get("status") in ("missing", "occluded", "depth_lost")
                a = {**a, **{axis: hit[axis] for axis in axes if axis in hit}}
            if not all(axis in a for axis in axes):
                return False, "需要完整的 x、y、z 坐标"
            try:
                xyz = tuple(float(a[axis]) for axis in axes)
                pitch = float(a.get("pitch", -40))
            except (TypeError, ValueError):
                return False, "x、y、z 必须是数字"
            if not all(math.isfinite(v) for v in (*xyz, pitch)):
                return False, "x、y、z、pitch 必须是有限数字"
            # 拒绝用未标定的近似坐标照射。
            approx_hit = self._approx_hit(*xyz, self.ctx.state.objects)
            if approx_hit:
                return False, ("%s 目前只有未标定的近似坐标（z 未测量），不能用于照射"
                               % approx_hit.get("name", "该物品"))
            if not bus_checked:
                ready, why = self._arm_bus_ready()
                if not ready:
                    return False, why
            try:
                starts = self.link.illumination_start() if self.geometry.shade else ()
                goal = item_point(hit["name"], xyz, self.geometry) if hit else xyz
                aim = plan_pose(*goal, pitch, geometry=self.geometry, bounds=self.pose_bounds,
                                starts=starts)
            except ValueError as exc:
                return False, str(exc)
            if generation != self.tracking.generation:
                return False, "跟踪已取消"
            if self.geometry.shade:
                self.link.illuminate(aim)
            else:
                self.link.pose(*aim.pose)
            if not self.link.last_ok:
                reason = getattr(self.link, "last_error", "")
                return False, f"主控未接受照射位姿：{reason or '设备拒绝或未确认'}"
            x, y, z, angle = aim.pose
            result = "已下发照射指令" if aim.miss <= 1 else "已下发近似位姿，无法精确照准"
            if aim.height_fallback:
                result += "，常规高度无解，使用备用高度"
            if hit and hit.get("id"):
                result += "，" + self.tracking.start(hit, xyz, aim.pose, a.get("_auto", True), generation)
            if remembered:
                result += "（使用上次可信位置）"
            return True, (f"{result}，灯头 ({x:g}, {y:g}, {z:g}) cm，俯仰 {angle:g}°，"
                          f"预计光轴偏差 {aim.miss:.1f} cm")
        elif name == "arm.action":
            action = str(a.get("name", "")).strip()
            if action not in ARM_ACTIONS:
                return False, ("未知动作 %r；可用：%s" % (action, "、".join(ARM_ACTIONS)))
            ready, why = self._arm_bus_ready()
            if not ready:
                return False, why
            self.link.action(action)
        elif name == "arm.home":
            ready, why = self._arm_bus_ready()
            if not ready:
                return False, why
            self.link.mode("idle")
            if not self.link.last_ok:
                return False, "未能切换到待机模式"
            self.link.home()
        elif name == "light.set":
            self.link.light(a.get("brightness", 60), a.get("cct", 50))
        return self.link.last_ok, ("设备已确认" if self.link.last_ok else
                                   getattr(self.link, "last_error", "") or "设备拒绝或未确认")

    def execute(self, plan: Plan, *, epoch=None) -> list[str]:
        if len(plan.calls)==1 and plan.calls[0].name=="arm.stop":
            return self._execute_steps(plan,0)
        if not hasattr(plan, "tracking_generation"):
            plan.tracking_generation = self.tracking.generation
        count = sum(c.name.startswith("arm.") for c in plan.calls)
        if count and isinstance(self.link, DeviceLink):
            try:
                with self.link.motion_sequence(epoch):
                    return self._execute_steps(plan, count)
            except TimeoutError as exc:
                first = next(c for c in plan.calls if c.name.startswith("arm."))
                plan._records = [self.ctx.note_action(first.name, first.args, False, str(exc))]
                return [f"✗ {first.name}: {exc}"]
        return self._execute_steps(plan, 0)

    def _execute_steps(self, plan: Plan, motion_count: int) -> list[str]:
        """按顺序执行。上一段运动失败时中止后续动作，不能跳过失败步骤继续动。"""
        notes: list[str] = []
        records = []
        moved = False
        for call in plan.calls:
            motion = call.name.startswith("arm.")
            try:
                if motion and motion_count:
                    if not moved:
                        self.link.wait_idle(interrupt_breathe=not getattr(plan, "reminder", False))
                    if getattr(plan,"reminder",False) and not self.senses.due():
                        raise RuntimeError("姿态已恢复，取消提醒")
                    if moved and call.name == "arm.point_at":
                        self.refresh_vision()
                    if motion_count > 1 and call.args.get("name") == "breathe":
                        raise ValueError("循环呼吸动作请单独执行")
                if motion_count and call.args.get("expression"):
                    saved = behavior.snapshot(self.link)
                args = call.args
                if call.name in ("arm.point_at", "arm.nudge_spot", "arm.center_spot"):
                    args = dict(args, _generation=getattr(plan, "tracking_generation", self.tracking.generation))
                    if call.name == "arm.point_at":
                        args["_auto"] = not any(c.name == "arm.focus" for c in plan.calls)
                ok, detail = self._dispatch(call.name, args)
                if ok and motion and motion_count:
                    moved = True
                    if motion_count > 1 or (self.brain is not None and call.args.get("name")!="breathe"):
                        if call.name not in ("arm.nudge_spot", "arm.center_spot"):
                            self.link.wait_idle()
                        if call.args.get("expression"):
                            self.last_expression = time.monotonic()
                            behavior.restore(self.link,saved)
                        detail += "，本步已完成"
            except Exception as exc:              # 越界、断连、参数缺失都走这里
                ok, detail = False, str(exc)
                print(f"[warn] {call.name} 失败: {exc}")
            rec = self.ctx.note_action(call.name, call.args, ok, detail)
            records.append(rec)
            notes.append(("✓ " if ok else "✗ ") + f"{call.name}: {detail}")
            if not ok:
                break
        plan._records = records
        return notes

    def on_utterance(self, text: str, source: str = "panel") -> Plan:
        """语音、面板输入、命令行 --say 都走这一个入口。

        锁：面板 /chat 和语音线程可能同时进来，整轮必须串行，
        否则两句话会交错写进同一轮 history，模型看到的世界就乱了。
        """
        epoch = getattr(self.link, "motion_epoch", None)
        with self._utter_lock:
            t0 = time.monotonic()
            tracking_generation = self.tracking.generation
            self.refresh_vision()
            if self.brain is not None:
                events = text.split("、") if source=="reminder" else []
                plan = self.brain.decide(self,"" if events else text,events)
                plan.reminder = bool(events)
                plan.tracking_generation = tracking_generation
                if self._stop.is_set() or (events and not set(events).intersection(self.senses.due())):
                    return Plan()
                if events:
                    def reminder_current():
                        return not self._stop.is_set() and bool(set(events).intersection(self.senses.due()))

                    if not plan.confidence or not plan.reply or not self.voice:
                        return Plan()
                    plan.pre_spoken = self.voice.notice(plan.reply, reminder_current)
                    if not plan.pre_spoken or not reminder_current():
                        return Plan()
                if source=="voice" and self.voice and plan.calls and plan.calls[0].name not in ("arm.stop", "tracking.stop"):
                    if self.voice.interrupted():
                        return Plan()
                    plan.pre_spoken = self.voice.announce(plan.reply)
                    if self.voice.interrupted():
                        return Plan()
                if self._stop.is_set():
                    return Plan()
                self.execute(plan,epoch=epoch)
                records = plan._records
                failed = next((r for r in records if not r.ok),None)
                approximate = any("无法精确照准" in r.detail for r in records)
                outcome = [{"tool":r.name,"ok":bool(r.ok),
                            "result":("近似照射" if "无法精确照准" in r.detail else "已确认")
                                     if r.ok else "执行失败"} for r in records]
                plan.intent = plan.reply
                plan.receipt = ""
                feedback = getattr(plan,"feedback","on_failure")
                if failed:
                    # 不将原始硬件错误或异常栈发送给云端。
                    failure = "执行失败，请查看面板日志。"
                    if "没看到" in failed.detail or "视觉未接入" in failed.detail:
                        failure = "目标已丢失，未执行照射。"
                    elif "位置尚未稳定" in failed.detail:
                        failure = "目标位置还没稳定，暂未照射。"
                    elif failed.name in ("arm.nudge_spot","arm.center_spot") and failed.detail in (
                            "光斑已到可调边界", "没有正在跟踪的物品", "当前高度没有可用的光斑落点",
                            "未确认灯头姿态，请回读同步后再试", "已取消微调"):
                        failure = failed.detail
                    elif "离线" in failed.detail:
                        failure = "当前设备离线，未执行。"
                    outcome[-1]["result"] = failure
                    plan.receipt = failure
                elif any("上次可信位置" in r.detail for r in records):
                    plan.receipt = "已按上次可信位置尝试照射，可能有偏差。"
                    for r, row in zip(records, outcome):
                        if "上次可信位置" in r.detail:
                            row["result"] = plan.receipt
                elif any("原光轴未照向桌面" in r.detail for r in records):
                    plan.receipt = "原来没有照向桌面，已按灯头下方的位置尝试微调。"
                    for r, row in zip(records, outcome):
                        if "原光轴未照向桌面" in r.detail:
                            row["result"] = plan.receipt
                elif approximate:
                    plan.receipt = "只能大致照向目标。"
                elif records and feedback=="always":
                    plan.receipt = "指令已获确认。"
                if plan.receipt and feedback!="none" and not events:
                    plan.receipt = self.brain.feedback_text(outcome,plan.receipt)
                if plan.receipt:
                    plan.reply = plan.receipt
                self.brain.history.append(dict(source=source,text=text,reply=plan.reply,results=outcome))
                self.brain.trace = dict(self.brain.trace,results=outcome,receipt=plan.receipt,elapsed_ms=round((time.monotonic()-t0)*1000))
            else:
                plan = Plan(reply="当前为手动调试，请使用控制按钮。语音与文字指令需选择全部启动。", confidence=0)
                records = []
            elapsed_ms = round((time.monotonic() - t0) * 1000, 1)

            turn = {
                "text": text,
                "source": source,
                "via": source,
                "ts": time.time(),
                "reply": plan.reply or "",
                "confidence": float(getattr(plan, "confidence", 0.0) or 0.0),
                "calls": [{"name": c.name, "args": dict(c.args or {})}
                          for c in (plan.calls or [])],
                "actions": [{"ok": bool(r.ok), "name": r.name,
                             "args": dict(r.args or {}), "detail": str(r.detail or ""),
                             "line": r.to_line()} for r in records],
                "elapsed_ms": elapsed_ms,
                "brain": brain_status(self.brain),
            }
            for callback in list(self._turn_listeners):
                try:
                    callback(turn)
                except Exception as exc:
                    print(f"[warn] turn listener 失败: {exc}")
            plan._turn = turn
            return plan

    def run(self) -> None:
        if self.video.url:
            self.video.open()
        if self._with_voice:
            self.voice = self._build_voice()
            voice_mode = str((self.cfg.get("voice") or {}).get("mode", "push") or "push").lower()
            if self.voice is not None:
                if voice_mode == "always":
                    self.voice.start()
                else:
                    # 默认按需录音：常开麦克风在嘈杂环境里识别率很差，改为面板点一下才录一句。
                    print("[voice] 按需录音模式：在面板点「点一下说话」才开始录音（麦克风默认不常开）",
                          flush=True)
        if self._with_panel:
            self._start_panel()
        print("[rt] 已启动，Ctrl+C 退出")
        last_link_warn = 0.0
        last_vision_poll = 0.0
        try:
            while not self._stop.is_set():
                now = time.monotonic()
                self.tracking.tick()
                if now - last_vision_poll >= 1.0:
                    last_vision_poll = now
                    try:
                        self.refresh_vision()
                        behavior.schedule(self)
                    except Exception as exc:
                        print(f"[rt] 读取视觉状态失败：{exc}", flush=True)
                if self.link is not None:
                    try:
                        self.link.poll(0.05)
                    except Exception as exc:
                        # 串口/设备重启时任何链路异常都不能带崩主循环（Web 面板寄存在这里）
                        now = time.monotonic()
                        if now - last_link_warn > 5.0:
                            last_link_warn = now
                            print(f"[rt] 设备链路异常，继续运行等待重连：{exc}", flush=True)
                        time.sleep(0.05)
                try:
                    frame = self.video.read(0.0)
                except Exception:
                    frame = None
                if frame is None:
                    # read(0) 立即返回。离线或摄像头未接通时没有 poll() 帮忙让出 CPU，
                    # 不睡这一下主循环会空转到满核。
                    time.sleep(0.01)
                    continue
                # 检测在独立的视觉进程里做（vision.demo --state 写 runs/state.json），
                # 这里由 refresh_vision() 轮询同步，不再自己跑模型。
        finally:
            self.shutdown()

    def _start_panel(self) -> None:
        """S04 挂载点：面板起不来不能拖垮整条链路（--no-panel 仍可演示）。"""
        try:
            from .panel.app import start_panel
            self.panel = start_panel(self, self.cfg)
        except Exception as exc:
            self.panel = None
            if self.cfg.get("panel", {}).get("unified"):
                raise
            print(f"[panel] 启动失败，跳过面板（其它功能不受影响）：{exc}")

    def stop(self) -> None:
        self._stop.set()

    def shutdown(self) -> None:
        self._stop.set()
        self.tracking.stop()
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
    ap.add_argument("--unified", action="store_true", help="启用一键启动的本机调试、手机遥控和统一退出")
    ap.add_argument("--debug-only", action="store_true", help="跳过视觉、云端和录音")
    ap.add_argument("--no-panel", action="store_true")
    ap.add_argument("--real-brain", action="store_true", help="离线设备模拟时也启用云端决策")
    ap.add_argument("--offline", action="store_true", help="不连 ESP32，只跑上下文与大脑")
    ap.add_argument("--no-voice", action="store_true", help="不开麦克风")
    conn = ap.add_mutually_exclusive_group()
    conn.add_argument("--serial", metavar="PORT", help="用 USB 串口连主控（覆盖配置）")
    conn.add_argument("--wifi", action="store_true", help="用 WiFi TCP 连主控（忽略配置里的 serial_port）")
    ap.add_argument("--say", default=None, help="说一句话，跑完一轮就退出（验证上下文链路）")
    ap.add_argument("--dump", action="store_true", help="打印本轮结构化决策和执行跟踪")
    a = ap.parse_args(argv)

    cfg = settings.load(a.cfg)
    if a.cfg:
        # 命令行直接启动时，云端动作库等独立读取配置的组件也应使用同一机型。
        os.environ["LAMP_CFG"] = str(Path(cfg["_path"]).resolve())
    if a.unified:
        cfg.setdefault("panel", {}).update(host="127.0.0.1", unified=True)
    if a.debug_only:
        cfg["camera"] = {"source":"vision"}
        a.no_voice = True
    if a.serial:
        cfg.setdefault("device", {})["serial_port"] = a.serial
    elif a.wifi:
        cfg.setdefault("device", {}).pop("serial_port", None)
    rt = Runtime(cfg, with_panel=not a.no_panel and not a.say,
                 manual_only=a.debug_only or (a.offline and not a.real_brain), connect_device=not a.offline)
    if a.debug_only:
        rt.senses.enabled = False
        if a.wifi and rt.link:
            from .panel.show import interfaces
            host = cfg["device"]["host"]
            rt.link._t.connect_allowed = lambda: any(i["matches"] for i in interfaces(host))
    rt._with_voice = not a.say and not a.no_voice

    if a.say:
        plan = rt.on_utterance(a.say)
        if a.dump:
            print(json.dumps(getattr(rt.brain, "trace", {}), ensure_ascii=False, indent=2))
        print(f"[brain] {plan.reply or '（无回复）'}  confidence={plan.confidence:.2f}")
        rt.shutdown()
        return 0

    signal.signal(signal.SIGINT, lambda *_: rt.stop())
    rt.run()
    return 0


if __name__ == "__main__":
    sys.exit(main())
