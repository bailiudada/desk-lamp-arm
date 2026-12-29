"""S04 · 上位机 Web 调试面板（FastAPI + WebSocket + MJPEG）。

面板的职责只有一个：**让人看见链路在干什么**，并且能手动静音调试。
所以这里不做业务判断，所有动作都落到既有的 ``DeviceLink`` / ``Runtime.on_utterance``：

    GET  /                 单页界面
    GET  /api/state        设备 + 世界状态 + 视频 + 大脑 + 语音（只读缓存）
    GET  /api/events       事件环（断线补拉用）
    POST /api/chat         一句话 -> Runtime.on_utterance（线程池，不阻塞事件循环）
    POST /api/command      原始文本命令（白名单，调试用）
    POST /api/light        亮度 / 色温，立即下发
    GET  /api/focus        读取 ID2 聚光位置
    POST /api/focus        调节 ID2 并回读确认
    POST /api/pose         世界坐标位姿
    POST /api/joint        四个关节角
    POST /api/action       播放命名动作
    POST /api/mode         切模式
    POST /api/home         回零 + 待机
    POST /api/sync         回读舵机同步软位姿
    POST /api/stop         急停
    POST /api/overlay      S02 / 演示脚本投递检测框与骨架
    POST /api/brain/reset  允许再次尝试云端
    GET  /stream.mjpg      MJPEG（服务端已叠好框和骨架）
    GET  /snapshot.jpg     当前帧
    WS   /ws              状态 2Hz + 事件推送

启动方式（``runtime._start_panel()`` 调用）::

    panel = PanelRuntime(rt, cfg)
    panel.start()
    uvicorn.Server(uvicorn.Config(panel.app, ...)).run()
"""
from __future__ import annotations

import asyncio
import json
import queue
import re
import secrets
import socket
import threading
import time
from contextlib import nullcontext
from dataclasses import asdict
from pathlib import Path
from urllib.parse import urlsplit

import uvicorn
from fastapi import Body, FastAPI, HTTPException, Query, WebSocket, WebSocketDisconnect
from fastapi.responses import (HTMLResponse, PlainTextResponse, Response,
                               StreamingResponse)
from fastapi.staticfiles import StaticFiles
from pydantic import BaseModel, Field
from starlette.concurrency import run_in_threadpool

from .draw import OverlayRenderer
from ..aim import ik_error, manual_ranges, manual_z_intervals, validate_manual_pose
from tools.arm_viewer.kinematics import WorldPose, inverse
from ..brain.brain import ACTION_LIST, ARM_ACTIONS, brain_status
from ..link.device_link import DeviceLink
from ..link.focus import FOCUS_MAX
from ..link.light import BRIGHTNESS_MAX
from ..world import ArmGeometry
from .hub import PANEL_VERSION, PanelHub
from .state import StatusCache
from .video import FrameEncoder, VisionStateOverlay

PRESET_LIST = [
    {"name": "night", "label": "夜灯", "brightness": 15, "cct": 20},
    {"name": "warm", "label": "暖光", "brightness": 50, "cct": 25},
    {"name": "neutral", "label": "中性", "brightness": 60, "cct": 50},
    {"name": "focus", "label": "专注", "brightness": 90, "cct": 70},
    {"name": "alert", "label": "提醒", "brightness": 85, "cct": 30},
    {"name": "off", "label": "关灯", "brightness": 0, "cct": 50},
]

MODES = [
    {"name": "manual", "label": "手动", "hint": "只接受命令，忽略视觉联动"},
    {"name": "idle", "label": "待机", "hint": "呼吸待机，可被语音唤醒"},
    {"name": "follow", "label": "跟随", "hint": "跟随桌面目标 / 人体"},
    {"name": "alert", "label": "提醒", "hint": "驼背提醒优先"},
    {"name": "talk", "label": "对话", "hint": "语音对话中"},
]

# 原始命令只放这些。servo / scan 会直接驱动舵机或占住总线很久，不做成网页按钮。
COMMAND_WHITELIST = {
    "help", "ver", "status", "pose", "joint", "roll", "action", "light",
    "mode", "stop", "sync", "home", "get", "diag", "event", "cfg",
}

_MODE_NAMES = {m["name"] for m in MODES}
_LINE_RE = re.compile(r"^[^\r\n]{1,200}$")


# ------------------------------------------------------------------ 请求模型
class ChatIn(BaseModel):
    text: str = Field(min_length=1, max_length=500)


class CommandIn(BaseModel):
    line: str = Field(min_length=1, max_length=200)


class LightIn(BaseModel):
    brightness: int = Field(strict=True, ge=0, le=BRIGHTNESS_MAX)
    cct: int = Field(default=50, strict=True, ge=0, le=100)


class FocusIn(BaseModel):
    target: int = Field(strict=True, ge=0, le=FOCUS_MAX)


class PoseIn(BaseModel):
    x: float
    y: float
    z: float
    pitch: float
    ms: int = Field(default=1500, ge=100, le=15000)


class RadialIn(BaseModel):
    object_id: str = Field(min_length=1, max_length=100)
    step_cm: int = Field(strict=True, ge=-1, le=1)


class JointIn(BaseModel):
    base: float = Field(ge=-90, le=90)
    shoulder: float = Field(ge=0, le=180)
    elbow: float = Field(ge=-90, le=90)
    wrist: float = Field(ge=-90, le=90)
    ms: int = Field(default=1500, ge=100, le=15000)


class RollIn(BaseModel):
    deg: float = Field(ge=-90, le=90)
    ms: int = Field(default=300, ge=50, le=5000)


class SwitchIn(BaseModel):
    enabled: bool = Field(strict=True)


class NameIn(BaseModel):
    name: str = Field(min_length=1, max_length=32)


# ------------------------------------------------------------------ 工具函数
def _link_lock(link):
    """复用 DeviceLink 内部的可重入锁；老版本 / 假实现没有锁就退化为无锁。"""
    return getattr(link, "_lock", None) or nullcontext()


def _mask_url(url: str) -> str:
    return re.sub(r"(password=)[^&]*", r"\1***", str(url or ""))


def _safe_world(rt) -> dict:
    ctx = getattr(rt, "ctx", None)
    state = getattr(ctx, "state", None)
    if state is None:
        return {}
    try:
        data = asdict(state)
    except Exception:
        return {}
    # 只保留 JSON 能表达的东西，防止以后有人往 WorldState 里塞对象
    return json.loads(json.dumps(data, ensure_ascii=False, default=str))


def _jsonable_plan(plan) -> dict:
    calls = []
    for c in getattr(plan, "calls", []) or []:
        calls.append({"name": getattr(c, "name", ""),
                      "args": getattr(c, "args", {})})
    return {
        "reply": getattr(plan, "reply", "") or "",
        "confidence": float(getattr(plan, "confidence", 0.0) or 0.0),
        "calls": calls,
    }


# ------------------------------------------------------------------ 面板主体
class PanelRuntime:
    """把 hub / cache / encoder / FastAPI 装在一起。

    构造只建对象，不启线程；``start()`` 才启动轮询与编码线程。
    单测可以直接拿 ``panel.app`` 用 TestClient 打，不需要真的监听端口。
    """

    def __init__(self, rt, cfg: dict | None = None):
        self.rt = rt
        self.cfg = cfg or getattr(rt, "cfg", {}) or {}
        pc = self.cfg.get("panel") or {}
        self.panel_cfg = pc
        self.host = str(pc.get("host", "127.0.0.1"))
        self.port = int(pc.get("port", 8080))
        # 每次启动换一个随机 token（和 S03 面板同一套办法）：页面里注入，
        # 之后所有 /api/*、视频流和 /ws 都必须带上它。默认只监听本机，
        # 要在局域网看就把 panel.host 改成 0.0.0.0——token 仍然是必需项。
        self.token = secrets.token_urlsafe(24)
        self.started_at = time.time()
        self._server: uvicorn.Server | None = None
        self._thread: threading.Thread | None = None
        self._chat_lock = threading.Lock()

        self.link = getattr(rt, "link", None)
        self.geometry = (self.link.geometry if isinstance(self.link, DeviceLink)
                         else ArmGeometry.from_config(self.cfg))
        self.desk_h = self.geometry.h
        self.hub = PanelHub(event_limit=int(pc.get("event_limit", 800)),
                            overlay_ttl_s=float(pc.get("overlay_ttl_s", 3.0)), geometry=self.geometry)
        if self.link is not None and hasattr(self.link, "subscribe"):
            self.link.subscribe(self.hub.on_device_event)
        # 语音轮次也通过 runtime 的 turn 回调投影到面板对话与日志，
        # 这样对着麦克风说话时面板能看到「听到什么 → 调了什么工具 → 回了什么」。
        self._turn_subscribed = bool(rt is not None and hasattr(rt, "subscribe_turn"))
        if self._turn_subscribed:
            rt.subscribe_turn(self._on_turn)

        self.cache = StatusCache(self.link,
                                 interval=float(pc.get("poll_interval_s", 1.0)),
                                 hub=self.hub)
        self.renderer = OverlayRenderer(
            max_width=int(pc.get("max_width", 960)),
            jpeg_quality=int(pc.get("jpeg_quality", 70)),
            show_hud=bool(pc.get("hud", True)),
        )
        # 面板视频/叠加的视觉来源：视觉进程直接写文件（runs/state.json + runs/frame.jpg），
        # hub 的 /api/overlay 仍兼容（演示脚本或旧流程），没有 POST 时用 state 文件兜底。
        vision_state = getattr(rt, "vision_state", None)
        origin_path = None
        try:
            host_dir = getattr(rt, "host_dir", None)
            if host_dir is None:
                cfg_path = self.cfg.get("_path") or "config/settings.yaml"
                host_dir = Path(cfg_path).resolve().parent.parent
            origin_path = Path(host_dir) / "calib" / "latest_T.json"
        except Exception:
            origin_path = None
        self.vision_overlay = (VisionStateOverlay(vision_state, max_age=3.5,
                                                   origin_path=origin_path)
                               if vision_state else None)
        self.encoder = FrameEncoder(
            getattr(rt, "video", None), self.hub, self.cache, self.renderer,
            fps=float(pc.get("fps", 10)), max_width=int(pc.get("max_width", 960)),
            jpeg_quality=int(pc.get("jpeg_quality", 70)), rt=rt,
            overlay_source=self.vision_overlay,
        )

        from .show import ShowService
        self.show = ShowService(self)
        self.app = self._build_app()
        self.show.mount(self.app)
        from tools.arm_viewer.server import create_app as create_viewer
        viewer = create_viewer(self, allow_motion=isinstance(self.link, DeviceLink))
        self.arm_bridge = viewer.state.arm_bridge
        self.viewer_player = viewer.state.preset_player
        self.app.mount("/viewer", viewer)
        self.app.state.panel = self
        self.url = ""

    # ------------------------------------------------------------ 生命周期
    def start(self) -> None:
        directory = self.panel_cfg.get("log_dir")
        if directory:
            root = Path(getattr(self.rt, "host_dir", None) or Path(__file__).resolve().parents[2])
            self.hub.start_log(root / directory)
            if self.hub.archive:
                print(f"[panel] 自动保存日志到 {self.hub.archive.path}", flush=True)
        voice = getattr(self.rt, "voice", None)
        if voice is not None:
            self.hub.log("VOICE", f"麦克风 {getattr(voice, 'microphone', None) or '系统默认'}")
            voice.on_error = lambda msg: self.hub.log("VOICE", msg, level="error")
        elif getattr(self.rt, "voice_start_error", ""):
            self.hub.log("VOICE", self.rt.voice_start_error, level="error")
        self.cache.start()
        self.encoder.start()

    def stop(self) -> None:
        if self._server is not None:
            self._server.should_exit = True
        if self._thread is not None:
            self._thread.join(timeout=3.0)
        self.show.stop()
        if self.viewer_player.playing:
            self.viewer_player.stop()
        self.encoder.stop()
        self.cache.stop()
        if self.link is not None and hasattr(self.link, "unsubscribe"):
            try:
                self.link.unsubscribe(self.hub.on_device_event)
            except Exception:
                pass
        if self._turn_subscribed and hasattr(self.rt, "unsubscribe_turn"):
            try:
                self.rt.unsubscribe_turn(self._on_turn)
            except Exception:
                pass

        self.hub.stop_log()

    # ------------------------------------------------------------ 状态汇总
    def state(self, compact: bool = False) -> dict:
        snap = self.cache.snapshot()
        dev_cfg = self.cfg.get("device") or {}
        snap["host"] = str(dev_cfg.get("host", ""))
        snap["port"] = int(dev_cfg.get("port", 8266) or 8266)
        snap["shoulder_height_cm"] = self.geometry.shoulder_height_cm
        snap["outlet_offset_cm"] = self.geometry.offset_cm
        snap["outlet_length_cm"] = self.geometry.light_length
        snap["outlet_pitch_deg"] = self.geometry.outlet_pitch_deg
        snap["outlet_right_cm"] = self.geometry.right_cm
        snap["min_light_z_cm"] = self.geometry.shade.min_height_cm if self.geometry.shade else None
        pose = snap.get("pose")
        if self.geometry.shade and pose and "z" in pose and "pitch" in pose:
            guard = self.geometry.shade
            snap["shade_lowest_z_cm"] = round(guard.lowest_z(pose["z"], pose["pitch"]), 1)
            snap["shade_clearance_cm"] = guard.clearance_cm
        if compact:
            # 保留 status.raw：前端「固件 status 原文」直接读它，
            # 之前这里把 raw 删掉，WebSocket 每 0.5s 一推就把原文面板清空。
            status = snap.get("status")
            if isinstance(status, dict):
                snap = {**snap, "status": dict(status)}
        world = _safe_world(self.rt)
        archive = self.hub.archive
        return {
            "ok": True,
            "ts": round(time.time(), 3),
            "server_time": time.strftime("%Y-%m-%d %H:%M:%S"),
            "panel": {**self.hub.stats(), "host": self.host, "port": self.port,
                      "log_file": archive.path.name if archive else "",
                      "log_error": archive.error if archive else self.hub.log_error},
            "device": snap,
            "world": world,
            "tracking": self.rt.tracking.snapshot() if hasattr(self.rt, "tracking") else {"active": False},
            "world_line": self._world_line(),
            "brain": self._brain_state(),
            "voice": self._voice_state(),
            "perception": getattr(getattr(self.rt,"senses",None),"state",{}),
            "reminder_paused": time.time()<getattr(getattr(self.rt,"senses",None),"paused_until",0),
            "reminders": getattr(getattr(self.rt,"senses",None),"enabled",False),
            "video": self.encoder.meta(),
            "overlay": self._overlay_summary(),
            "camera": self._camera_state(),
            "actions": ACTION_LIST,
            "presets": PRESET_LIST,
            "modes": MODES,
            "commands": sorted(COMMAND_WHITELIST),
            "limits": manual_ranges((self.cfg.get("safety") or {}).get("pose_bounds") or {}, self.geometry),
        }

    def _world_line(self) -> str:
        try:
            return self.rt.ctx.state.to_line()
        except Exception:
            return ""

    def _brain_state(self) -> dict:
        return brain_status(getattr(self.rt, "brain", None))

    def _overlay_summary(self) -> dict:
        """叠加层摘要：优先 hub（POST /api/overlay），否则读视觉进程的 state 文件。"""
        summary = self.hub.overlay_summary()
        if self.vision_overlay is None:
            return summary
        if summary.get("detections") and not summary.get("stale"):
            return summary
        data = self.vision_overlay.get()
        if data is None:
            return summary
        dets = list(data.get("detections") or [])
        pose = data.get("pose") or {}
        return {
            "detections": dets,
            "count": len(dets),
            "pose": bool(pose),
            "angle": pose.get("angle") if pose else None,
            "age_s": data.get("age_s"),
            "stale": False,
            "seq": summary.get("seq", 0),
            "source": data.get("source", "vision"),
            "origin": data.get("origin"),
        }

    def _voice_state(self) -> dict:
        voice = getattr(self.rt, "voice", None)
        thread = getattr(voice, "_thread", None) if voice is not None else None
        return {
            "enabled": voice is not None,
            "running": bool(thread and thread.is_alive()),
            "mode": "always" if thread and thread.is_alive() else "push",
            "phase": str(getattr(voice, "phase", "") or ""),
            "last_text": str(getattr(voice, "last_text", "") or ""),
            "last_reply": str(getattr(voice, "last_reply", "") or ""),
            "last_ok": getattr(voice, "last_ok", None),
            "last_ts": getattr(voice, "last_ts", 0.0) or 0.0,
            "last_audio_source": str(getattr(voice, "last_audio_source", "") or ""),
            "last_error": str(getattr(voice, "last_error", "") or "")[:300],
        }

    def _camera_state(self) -> dict:
        cam = self.cfg.get("camera") or {}
        video = getattr(self.rt, "video", None)
        src_mode = str(cam.get("source") or "").lower()
        return {
            "url": _mask_url(getattr(video, "meta", {}).get("url", "")
                             if video is not None else cam.get("stream_vision", "")),
            "transport": cam.get("transport", "tcp") if src_mode == "rtsp" else "vision_file",
            "configured": bool(src_mode != "rtsp" or cam.get("stream_vision")),
        }

    # ------------------------------------------------------------ 动作落地
    def _require_link(self):
        if self.link is None:
            raise HTTPException(503, "离线模式：没有设备链路，先启动 runtime 并连上 ESP32")
        return self.link

    def _call(self, label: str, fn, *args, **kwargs) -> dict:
        link = self._require_link()
        try:
            with _link_lock(link):
                lines = fn(*args, **kwargs)
                ok = bool(getattr(link, "last_ok", True))
        except ValueError as exc:                       # 越界 / 参数非法
            self.hub.log("CMD", f"{label} 被拒绝：{exc}", level="warn")
            raise HTTPException(400, str(exc)) from exc
        except ConnectionError as exc:                  # 设备离线
            self.hub.log("CMD", f"{label} 失败：{exc}", level="error")
            raise HTTPException(503, f"设备不可达：{exc}") from exc
        except Exception as exc:
            self.hub.log("CMD", f"{label} 异常：{exc}", level="error")
            raise HTTPException(500, f"命令执行异常：{exc}") from exc

        rows = lines if isinstance(lines, list) else []
        self.hub.publish("command", "success" if ok else "error", "CMD",
                         f"{label} → {'OK' if ok else 'ERR'}",
                         data={"lines": rows[-10:]})
        return {"ok": ok, "lines": rows, "label": label}

    def _queued_motion(self, label, fn, *args):
        link = self._require_link()
        if not isinstance(link, DeviceLink):
            return self._call(label, fn, *args)
        try:
            with link.motion_sequence():
                link.wait_idle(interrupt_breathe=True)
                return self._call(label, fn, *args)
        except (RuntimeError, TimeoutError) as exc:
            self.hub.log("CMD", f"{label} 未执行：{exc}", level="warn")
            raise HTTPException(409, str(exc)) from exc

    def _send_manual_pose(self, pose, duration_ms):
        link = self._require_link()
        st = link.status()
        length = float(st.l4 or 0.0)
        if not link.last_ok or not 1 < length < 60:
            raise ValueError("未能确认主控的 L4，无法校验精确位姿")
        wire = self.geometry.wire_pose(pose)
        solution = inverse(WorldPose(*wire), link_length=length)
        if not solution.ok:
            raise ValueError(ik_error(solution))
        if self.geometry.shade:
            return link.manual_pose(pose, duration_ms)
        return link.pose(*pose, duration_ms)

    def do_command(self, line: str) -> dict:
        line = (line or "").strip()
        if not _LINE_RE.match(line):
            raise HTTPException(400, "命令不能为空、不能含换行，最长 200 字符")
        op = line.split()[0].lower()
        if op not in COMMAND_WHITELIST:
            raise HTTPException(
                400, f"不允许的命令 {op!r}；可用：{', '.join(sorted(COMMAND_WHITELIST))}")
        self._require_link()
        if op == "stop" and hasattr(self.rt, "tracking"):
            self.rt.tracking.stop()
        if op == "light":
            args = line.split()[1:]
            if len(args) != 2 or not all(re.fullmatch(r"[0-9]+", arg) for arg in args):
                raise HTTPException(400, "请使用 light 亮度(0–200) 色温(0–100)")
            result = self._call(line, self.link.light, *map(int, args))
            return dict(result, line=line)
        self.hub.log("CMD", f"→ {line}", level="info")
        link = self.link
        try:
            with _link_lock(link):
                rows = link._cmd(line)
                ok = bool(getattr(link, "last_ok", True))
        except ConnectionError as exc:
            self.hub.log("CMD", f"{line} 失败：{exc}", level="error")
            raise HTTPException(503, f"设备不可达：{exc}") from exc
        except Exception as exc:
            self.hub.log("CMD", f"{line} 异常：{exc}", level="error")
            raise HTTPException(500, f"命令执行异常：{exc}") from exc
        self.hub.publish("command", "success" if ok else "error", "CMD",
                         f"← {'OK' if ok else 'ERR'} {op}",
                         data={"lines": rows[-10:]})
        return {"ok": ok, "line": line, "lines": rows}

    def _on_turn(self, turn: dict) -> None:
        """runtime.on_utterance 的观察者：把一轮对话投影成对话流 + 工具日志。"""
        if not isinstance(turn, dict):
            return
        via = str(turn.get("source") or "panel")
        source = {"voice":"VOICE","reminder":"提醒"}.get(via,"PANEL")
        text = str(turn.get("text") or "")
        self.hub.publish("chat", "info", source, f"你说：{text}",
                         data={"via": via, "ts": turn.get("ts")})
        for act in (turn.get("actions") or []):
            line = str(act.get("line") or "")
            if not line:
                line = f"{act.get('name', '')} → {'成功' if act.get('ok') else '失败'}"
            self.hub.publish("command", "success" if act.get("ok") else "error",
                             "TOOL", line, data={"via": via, "args": [act.get("name", "")]})
        reply = str(turn.get("reply") or "")
        elapsed = float(turn.get("elapsed_ms") or 0.0)
        if reply:
            ev = self.hub.publish("chat", "info", "BRAIN", f"小灯：{reply}",
                                  data={"via": via, "ts": turn.get("ts"),
                                        "calls": list(turn.get("calls") or []),
                                        "actions": [{"ok": bool(a.get("ok")),
                                                     "name": a.get("name", "")}
                                                    for a in (turn.get("actions") or [])],
                                        "elapsed_ms": elapsed,
                                        "degraded": bool((turn.get("brain") or {}).get("degraded"))})
            turn["reply_seq"] = ev.seq
        ev_done = self.hub.publish(
            "log", "info", "BRAIN",
            f"本轮完成：{len(turn.get('calls') or [])} 个工具 · {elapsed:.0f} ms",
            data={"elapsed_ms": elapsed, "via": via})
        turn["done_seq"] = ev_done.seq

    def do_chat(self, text: str) -> dict:
        text = (text or "").strip()
        if not text:
            raise HTTPException(400, "说点什么")
        if len(text) > 500:
            raise HTTPException(400, "一句话最长 500 字")

        if not self._turn_subscribed:
            self.hub.log("PANEL", f"你说：{text}", kind="chat")
        ticket = getattr(self.link, "motion_epoch", None)
        with self._chat_lock:
            if ticket != getattr(self.link, "motion_epoch", None):
                raise HTTPException(409, "设备状态已变化，已取消排队中的请求")
            # t0 要在拿到锁之后取：前一轮对话可能刚刚执行完工具，
            # 如果把它的 action 算进本轮，聊天里的工具标签就会张冠李戴。
            t0 = time.monotonic()
            try:
                plan = self.rt.on_utterance(text)
            except Exception as exc:
                self.hub.log("BRAIN", f"处理失败：{exc}", level="error")
                raise HTTPException(500, f"对话处理失败：{exc}") from exc
            elapsed = (time.monotonic() - t0) * 1000
            turn = getattr(plan, "_turn", None)
            if self._turn_subscribed and isinstance(turn, dict):
                data = {
                    "reply": str(turn.get("reply") or getattr(plan, "reply", "") or ""),
                    "confidence": float(turn.get("confidence",
                                                  getattr(plan, "confidence", 0.0)) or 0.0),
                    "calls": list(turn.get("calls") or []),
                    "event_seq": turn.get("reply_seq"),
                    "elapsed_ms": round(float(turn.get("elapsed_ms", elapsed)), 1),
                    "actions": [{
                        "ok": bool(a.get("ok", False)),
                        "name": a.get("name", ""),
                        "detail": str(a.get("detail", ""))[:200],
                        "line": str(a.get("line", "")),
                    } for a in (turn.get("actions") or [])],
                    "brain": self._brain_state(),
                    "via": turn.get("source", "panel"),
                }
                return data
            records = [a for a in list(getattr(getattr(self.rt, "ctx", None),
                                               "_actions", []) or [])
                       if float(getattr(a, "ts", 0.0)) >= t0 - 0.001]

        for rec in records:
            try:
                line = rec.to_line()
            except Exception:
                line = str(rec)
            self.hub.log("TOOL", line, level="success" if getattr(rec, "ok", False)
                         else "error", kind="command")
        data = _jsonable_plan(plan)
        reply_event = None
        if data["reply"]:
            reply_event = self.hub.log("BRAIN", f"小灯：{data['reply']}", kind="chat")
        self.hub.log("BRAIN",
                     f"本轮完成：{len(data['calls'])} 个工具 · {elapsed:.0f} ms",
                     data={"elapsed_ms": round(elapsed, 1)})
        data.update({
            # 前端用这个 seq 去重：WS 事件和 HTTP 应答是同一句话，只显示一次
            "event_seq": reply_event.seq if reply_event is not None else None,
            "elapsed_ms": round(elapsed, 1),
            "actions": [{"ok": bool(getattr(r, "ok", False)),
                         "name": getattr(r, "name", ""),
                         "detail": str(getattr(r, "detail", ""))[:200],
                         "line": str(getattr(r, "to_line", lambda: "")())}
                        for r in records],
            "brain": self._brain_state(),
        })
        return data

    # ------------------------------------------------------------ FastAPI
    def _authorized(self, token: str) -> bool:
        return bool(token) and secrets.compare_digest(token, self.token)

    def _host_ok(self, host: str) -> bool:
        """默认只认本机；显式绑定 0.0.0.0 时放宽 Host，token 仍是必需项。"""
        if self.host in ("0.0.0.0", "::", ""):
            return bool(host)
        return host in (f"127.0.0.1:{self.port}", f"localhost:{self.port}")

    def _build_app(self) -> FastAPI:
        app = FastAPI(title="小灯 · 上位机调试面板", version=PANEL_VERSION,
                      docs_url=None, redoc_url=None, openapi_url=None)
        static_dir = Path(__file__).with_name("static")

        # ---------------- 鉴权 ----------------
        # 和 S03 面板一致：Host 必须是本机地址（挡 DNS rebinding），
        # 静态资源和首页靠 Host 校验放行，其余全部要 token。
        # 视频流与 WebSocket 无法自定义请求头，所以也接受 ?token=。
        @app.middleware("http")
        async def guard(request, call_next):
            host = request.headers.get("host", "")
            if not self._host_ok(host):
                return PlainTextResponse("请从本机打开控制面板", status_code=403)
            if request.method == "POST":
                origin = request.headers.get("origin", "")
                if origin and not self._host_ok(urlsplit(origin).netloc):
                    return PlainTextResponse("请求来源不正确", status_code=403)
            path = request.url.path
            if path.startswith("/viewer/") and request.client.host not in ("127.0.0.1","::1","testclient"):
                return PlainTextResponse("3D 调试仅限本机", status_code=403)
            public = (path in ("/", "/favicon.ico", "/show", "/viewer/") or
                      path.startswith(("/static/", "/viewer/vendor/")))
            if not public:
                token = request.headers.get("x-panel-token") or request.query_params.get("token", "")
                if not self._authorized(token):
                    return PlainTextResponse("面板令牌无效", status_code=403)
            scripts = "script-src 'self'"
            if path == "/viewer/":
                request.state.nonce = secrets.token_urlsafe(24)
                scripts += f" 'nonce-{request.state.nonce}'"
            resp = await call_next(request)
            resp.headers["Content-Security-Policy"] = (
                "default-src 'self'; img-src 'self' data: blob:; "
                f"style-src 'self' 'unsafe-inline'; {scripts}; "
                "connect-src 'self'; frame-ancestors 'none'; form-action 'none'")
            resp.headers["X-Content-Type-Options"] = "nosniff"
            return resp

        # ---------------- 页面 ----------------
        @app.get("/", response_class=HTMLResponse)
        def index() -> HTMLResponse:
            html = (static_dir / "index.html").read_text(encoding="utf-8")
            html = html.replace("__PANEL_TOKEN__", self.token)
            html = html.replace("__PANEL_VERSION__", PANEL_VERSION)
            if self.panel_cfg.get("unified"):
                html = html.replace('id="quit-all" hidden', 'id="quit-all"')
            return HTMLResponse(html, headers={"Cache-Control": "no-store"})

        @app.get("/favicon.ico")
        def favicon() -> Response:
            return Response(status_code=204)

        @app.get("/api/health")
        def health() -> dict:
            return {"ok": True, "version": PANEL_VERSION}

        # ---------------- 状态 ----------------
        @app.get("/api/state")
        def get_state() -> Response:
            return Response(json.dumps(self.state(), ensure_ascii=False),
                            media_type="application/json",
                            headers={"Cache-Control": "no-store"})

        @app.get("/api/events")
        def get_events(after: int = Query(default=0, ge=0),
                       limit: int = Query(default=200, ge=1, le=1000)) -> dict:
            return {"events": self.hub.recent(after, limit),
                    "last": self.hub.last_seq(), "now": round(time.time(), 3)}

        @app.get("/api/logs.txt", response_class=PlainTextResponse)
        def logs_text() -> PlainTextResponse:
            rows = []
            for ev in self.hub.recent(0, 1000):
                stamp = time.strftime("%H:%M:%S", time.localtime(ev["ts"]))
                rows.append(f"[{stamp}] {ev['level'].upper():7} {ev['source']:6} {ev['text']}")
            return PlainTextResponse("\n".join(rows), headers={
                "Content-Disposition": 'attachment; filename="lamp-panel.log"',
                "Cache-Control": "no-store"})

        # ---------------- 对话 ----------------
        @app.post("/api/chat")
        async def chat(body: ChatIn) -> dict:
            return await run_in_threadpool(self.do_chat, body.text)

        # ---------------- 原始命令 ----------------
        @app.post("/api/command")
        async def command(body: CommandIn) -> dict:
            return await run_in_threadpool(self.do_command, body.line)

        # ---------------- 灯光 ----------------
        @app.post("/api/light")
        async def light(body: LightIn) -> dict:
            return await run_in_threadpool(
                self._call, f"灯光 {body.brightness}/{body.cct}",
                self._require_link().light, body.brightness, body.cct)

        @app.get("/api/focus")
        def read_focus() -> dict:
            link = self._require_link()
            if not isinstance(link, DeviceLink):
                raise HTTPException(503, "当前连接不支持聚光回读")
            try:
                return {"actual": link.read_focus()}
            except (RuntimeError, OSError) as exc:
                raise HTTPException(503, str(exc)) from exc

        @app.post("/api/focus")
        def focus(body: FocusIn) -> dict:
            if not isinstance(self._require_link(), DeviceLink):
                raise HTTPException(503, "当前连接不支持聚光控制")
            if self.viewer_player.playing:
                raise HTTPException(409, "请先停止预设播放")
            try:
                result = self.arm_bridge.set_focus(body.target)
            except (RuntimeError, OSError, ValueError) as exc:
                self.hub.log("CMD", f"调焦至 {body.target} 未确认，{exc}", level="warn")
                code = 503 if isinstance(exc, OSError) and not isinstance(exc, TimeoutError) else 409
                raise HTTPException(code, str(exc)) from exc
            state = "已到位" if result["ok"] else "未到位"
            self.hub.log("CMD", f"ID2 调焦{state}，起点 {result['before']}，目标 {body.target}，实测 {result['actual']}",
                         level="success" if result["ok"] else "warn", kind="command")
            return result

        # ---------------- 位姿 / 关节 ----------------
        @app.get("/api/pose/heights")
        def pose_heights(x: float = Query(allow_inf_nan=False), y: float = Query(allow_inf_nan=False),
                         pitch: float = Query(allow_inf_nan=False)) -> dict:
            bounds = (self.cfg.get("safety") or {}).get("pose_bounds") or {}
            return {"intervals": manual_z_intervals(x, y, pitch, bounds, self.geometry)}

        @app.post("/api/pose")
        async def pose(body: PoseIn) -> dict:
            requested = (body.x, body.y, body.z, body.pitch)
            bounds = (self.cfg.get("safety") or {}).get("pose_bounds") or {}
            try:
                target = validate_manual_pose(requested, bounds, self.geometry)
            except ValueError as exc:
                self.hub.log("CMD", f"手动位姿 {requested} 被拒绝：{exc}", level="warn")
                raise HTTPException(400, str(exc)) from exc
            label = "桌面系位姿 (%.1f, %.1f, %.1f) pitch=%.1f" % target
            result = await run_in_threadpool(
                self._queued_motion, label, self._send_manual_pose, target, body.ms)
            return {**result, "adjusted": False, "pose": target}

        @app.post("/api/joint")
        async def joint(body: JointIn) -> dict:
            return await run_in_threadpool(
                self._call, "关节 %.0f/%.0f/%.0f/%.0f"
                % (body.base, body.shoulder, body.elbow, body.wrist),
                self._require_link().joint, body.base, body.shoulder,
                body.elbow, body.wrist, body.ms)

        @app.post("/api/roll")
        async def roll(body: RollIn) -> dict:
            return await run_in_threadpool(
                self._call, f"灯头自转 {body.deg:.0f}°",
                self._require_link().roll, body.deg, body.ms)

        # ---------------- 动作 / 模式 ----------------
        @app.post("/api/action")
        async def action(body: NameIn) -> dict:
            if body.name not in ARM_ACTIONS:
                raise HTTPException(400, f"未知动作 {body.name!r}")
            return await run_in_threadpool(
                self._queued_motion, f"动作 {body.name}",
                self._require_link().action, body.name)

        @app.post("/api/mode")
        async def mode(body: NameIn) -> dict:
            if body.name not in _MODE_NAMES:
                raise HTTPException(400, f"未知模式 {body.name!r}")
            return await run_in_threadpool(
                self._call, f"模式 {body.name}",
                self._require_link().mode, body.name)

        # ---------------- 回零 / 同步 / 急停 ----------------
        @app.post("/api/home")
        async def home() -> dict:
            link = self._require_link()

            def _home():
                link.mode("idle")
                return link._cmd("home 1500")

            return await run_in_threadpool(self._queued_motion, "回零", _home)

        @app.post("/api/sync")
        async def sync() -> dict:
            return await run_in_threadpool(
                self._call, "回读舵机 sync",
                self._require_link().sync)

        @app.post("/api/tracking/radial")
        async def adjust_radial(body: RadialIn) -> dict:
            self._require_link()
            ok, detail = await run_in_threadpool(
                self.rt.tracking.adjust_radial, body.object_id, body.step_cm)
            return {"ok": ok, "detail": detail}

        @app.post("/api/tracking/stop")
        async def stop_tracking() -> dict:
            self.rt.tracking.stop()
            return {"ok": True}

        @app.post("/api/stop")
        async def stop() -> dict:
            if hasattr(self.rt, "tracking"):
                self.rt.tracking.stop()
            return await run_in_threadpool(
                self._call, "急停 stop",
                self._require_link().stop)

        # ---------------- 视觉叠加 ----------------
        @app.post("/api/overlay")
        async def overlay(payload: dict = Body(...)) -> dict:
            if not isinstance(payload, dict):
                raise HTTPException(400, "需要 JSON 对象")
            summary = self.hub.set_overlay(payload)
            return {"ok": True, "overlay": summary}

        @app.get("/api/overlay")
        def overlay_state() -> dict:
            return {"overlay": self.hub.overlay_summary()}

        # ---------------- 语音（按需录音：面板点一下录一句） ----------------
        @app.post("/api/voice/continuous")
        async def continuous(body: SwitchIn):
            return await run_in_threadpool(self.rt.set_continuous,body.enabled)

        @app.post("/api/reminders")
        async def reminders(body: SwitchIn):
            self.rt.senses.enabled = body.enabled
            self.rt.senses.paused_until = 0
            return {"ok":True}

        @app.post("/api/calibrate-posture")
        async def calibrate():
            self.rt.senses.calibrate()
            return {"ok":True}

        @app.get("/api/decision")
        def decision():
            return getattr(self.rt.brain,"trace",{})

        @app.get("/api/custom-actions")
        def custom_actions():
            from ..brain.agent import library
            return {k:p["label"] for k,p in library().items()}

        @app.post("/api/custom-actions")
        async def custom_action(body: NameIn):
            from ..behavior import run_preset
            self._require_link()
            return await run_in_threadpool(run_preset,self.rt,body.name)

        @app.post("/api/voice/listen")
        async def voice_listen() -> dict:
            fn = getattr(self.rt, "listen_once", None)
            if not callable(fn):
                raise HTTPException(400, "当前运行时没有按需录音能力")
            res = await run_in_threadpool(fn)
            return res if isinstance(res, dict) else {"ok": True}

        @app.post("/api/voice/cancel")
        async def voice_cancel() -> dict:
            fn = getattr(self.rt, "cancel_listen", None)
            if callable(fn):
                await run_in_threadpool(fn)
            return {"ok": True}

        # ---------------- 大脑 ----------------
        @app.post("/api/brain/reset")
        async def brain_reset() -> dict:
            brain = getattr(self.rt, "brain", None)
            reset = getattr(brain, "reset", None)
            if reset is None:
                raise HTTPException(400, "当前大脑没有 reset()")
            reset()
            self.hub.log("BRAIN", "已允许再次尝试云端", level="success")
            return {"ok": True, "brain": self._brain_state()}

        # ---------------- 视频 ----------------
        @app.get("/stream.mjpg")
        def stream_mjpg() -> StreamingResponse:
            def gen():
                last = 0
                try:
                    while True:
                        item = self.encoder.wait_jpeg(last, timeout=2.5)
                        if item is None:
                            break
                        last, jpg = item
                        yield (b"--frame\r\nContent-Type: image/jpeg\r\n"
                               b"Content-Length: " + str(len(jpg)).encode() +
                               b"\r\nCache-Control: no-store\r\n\r\n" + jpg + b"\r\n")
                except (GeneratorExit, asyncio.CancelledError):
                    return

            return StreamingResponse(
                gen(), media_type="multipart/x-mixed-replace; boundary=frame",
                headers={"Cache-Control": "no-store", "X-Accel-Buffering": "no"})

        @app.get("/snapshot.jpg")
        def snapshot() -> Response:
            _, jpg, _ = self.encoder.latest()
            if jpg is None:
                jpg = self.renderer.placeholder("等待画面", "video/encoder 尚未就绪")
            name = time.strftime("lamp-%Y%m%d-%H%M%S.jpg")
            return Response(jpg, media_type="image/jpeg", headers={
                "Content-Disposition": f'inline; filename="{name}"',
                "Cache-Control": "no-store"})

        # ---------------- WebSocket ----------------
        @app.websocket("/ws")
        async def websocket_endpoint(ws: WebSocket) -> None:
            # WS 握手在浏览器里不能自定义头，只能靠 ?token=；
            # token 是随机且页面注入的，跨站页面拿不到，所以这里只校验 token。
            token = (ws.query_params.get("token")
                     or ws.headers.get("x-panel-token", ""))
            if not self._authorized(token):
                await ws.close(code=4403)
                return
            await ws.accept()
            q = self.hub.subscribe()
            outbox: asyncio.Queue = asyncio.Queue()
            self.hub.log("PANEL", "浏览器已连接", kind="system")

            async def sender() -> None:
                await ws.send_json({"type": "hello", "version": PANEL_VERSION,
                                    "ts": time.time()})
                last_state = 0.0
                while True:
                    try:
                        msg = await asyncio.wait_for(outbox.get(), timeout=0.45)
                    except asyncio.TimeoutError:
                        msg = None
                    if msg is not None:
                        await ws.send_json(msg)
                    while True:
                        try:
                            ev = q.get_nowait()
                        except queue.Empty:
                            break
                        await ws.send_json({"type": "event", "data": ev})
                    now = time.monotonic()
                    if now - last_state >= 0.5:
                        await ws.send_json({"type": "state",
                                            "data": self.state(compact=True)})
                        last_state = now

            async def receiver() -> None:
                while True:
                    try:
                        msg = await ws.receive_json()
                    except (WebSocketDisconnect, RuntimeError):
                        return
                    if isinstance(msg, dict) and msg.get("type") == "ping":
                        await outbox.put({"type": "pong", "ts": time.time()})

            tasks = [asyncio.create_task(sender()), asyncio.create_task(receiver())]
            try:
                done, pending = await asyncio.wait(
                    tasks, return_when=asyncio.FIRST_COMPLETED)
                for t in pending:
                    t.cancel()
                await asyncio.gather(*pending, return_exceptions=True)
                for t in done:
                    exc = t.exception()
                    if exc and not isinstance(exc, (WebSocketDisconnect, asyncio.CancelledError)):
                        raise exc
            except (WebSocketDisconnect, asyncio.CancelledError):
                pass
            finally:
                self.hub.unsubscribe(q)
                try:
                    await ws.close()
                except Exception:
                    pass
                self.hub.log("PANEL", "浏览器已断开", kind="system")

        if static_dir.is_dir():
            app.mount("/static", StaticFiles(directory=str(static_dir)), name="static")
        return app

    # ------------------------------------------------------------ 启动
    def serve_url(self) -> str:
        host = self.host
        if host in ("0.0.0.0", "::", ""):
            host = "127.0.0.1"
        return f"http://{host}:{self.port}"


def _assert_port_free(host: str, port: int) -> None:
    bind_host = "127.0.0.1" if host in ("0.0.0.0", "::", "") else host
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
        try:
            s.bind((bind_host, int(port)))
        except OSError as exc:
            raise RuntimeError(
                f"面板端口 {port} 已被占用（{exc}）。改 settings.yaml 的 panel.port，"
                f"或关掉占用它的程序。") from exc


def start_panel(rt, cfg: dict | None = None) -> PanelRuntime:
    """给 ``runtime._start_panel()`` 用：起线程 + uvicorn，返回可 stop 的对象。"""
    panel = PanelRuntime(rt, cfg)
    _assert_port_free(panel.host, panel.port)
    panel.start()

    config = uvicorn.Config(panel.app, host=panel.host, port=panel.port,
                            log_level="warning", access_log=False, lifespan="off")
    server = uvicorn.Server(config)
    thread = threading.Thread(target=server.run, name="panel-uvicorn", daemon=True)
    thread.start()

    deadline = time.monotonic() + 8.0
    while not server.started and thread.is_alive() and time.monotonic() < deadline:
        time.sleep(0.05)
    if not server.started:
        panel.stop()
        raise RuntimeError(f"面板未能启动（{panel.serve_url()}），看 uvicorn 日志")

    panel._server = server
    panel._thread = thread
    panel.url = panel.serve_url()
    print(f"[panel] 调试面板已启动：{panel.url}")
    print(f"[panel] 绑定 {panel.host}:{panel.port} · 画面 {panel.encoder.fps:g} fps · "
          f"socket 共享 rt.video（不另开 RTSP）")
    if panel.panel_cfg.get("unified") and panel.link is not None:
        panel.show.auto_start()
    return panel
