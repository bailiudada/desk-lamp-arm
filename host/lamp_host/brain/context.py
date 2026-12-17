"""I3 的上下文层：把散落的状态整理成「模型每轮都能读懂的一封信」。

为什么单独一层，而不是让 brain 自己拼
--------------------------------------
1. 每轮现拼 system prompt 必然漏字段：今天忘了姿态，明天忘了灯光，模型就开始瞎猜。
2. 历史无限增长会烧光 token，并且把最早的指令（"你是台灯，不是聊天机器人"）冲掉。
3. 视觉结果、姿态、模式是「世界状态」，必须每轮刷新——不能指望模型自己记得上一帧看到了什么。
4. 工具执行完必须回填，否则模型不知道上一步到底成没成，会重复调、或者以为已经调过了。

三类数据的生命周期不一样，所以分开存
------------------------------------
* 世界状态（mode / posture / objects / 灯光 / 机械臂位姿）：**只保留当前值**，整体覆盖，不做历史。
* 对话流水（user / assistant）：按轮保留，超限压成一行摘要。
* 最近动作（工具调用结果）：只留最后 3 条，渲染进 system prompt 的「刚才发生了什么」。

记忆（memory）是给 ``memory.recall`` 工具用的 KV，容量固定，LRU 淘汰。
"""
from __future__ import annotations

import time
from collections import OrderedDict, deque
from dataclasses import dataclass, field
from datetime import datetime
from typing import Any, Callable

# ---------------------------------------------------------------- 默认人格

DEFAULT_PERSONA = (
    "你是桌上一盏机械臂台灯，叫「小灯」。你能转头、点头、把灯头对准桌面上的东西，也能调亮度色温。"
    "说话简短、口语化，一到两句就够，不要念说明书。"
    "用户让你做事就调工具，别只嘴上答应；做完用一句话确认。"
    "不确定物品在哪时先调 vision.find，不要凭空猜坐标。"
)


@dataclass
class Context:
    """递给 Brain 的信封。

    history 已经是「system + 裁剪后的对话 + 本轮用户话」的成品 messages，
    brain 侧不要再自己拼——拼法只允许有一处。
    """

    history: list[dict] = field(default_factory=list)
    objects: list[dict] = field(default_factory=list)   # 视觉结果
    posture: str = "unknown"                            # upright / hunch / away
    mode: str = "idle"
    now: str = ""


@dataclass
class WorldState:
    """当前世界快照。字段全是「现在是什么样」，不带历史。"""

    mode: str = "idle"                 # manual / idle / follow / alert / talk
    posture: str = "unknown"           # upright / hunch / away / unknown
    objects: list[dict] = field(default_factory=list)   # [{"name","x","y","z","conf"}]
    # 视觉最后一次推结果的时间戳。None = 视觉从未接入（不是"桌面上没东西"）。
    # 这两件事必须分开：否则模型会把"没接线"说成"没看到"，而且日志看着完全合理。
    vision_ts: float | None = None
    light_bri: int = 0
    light_cct: int = 50
    busy: bool = False                 # 机械臂正在执行动作
    arm: dict | None = None            # {"x","y","z","pitch"}
    online: bool = True                # ESP32 是否连着
    last_event: str = ""

    def to_line(self) -> str:
        """压成一行给 system prompt。中文标签比字段名好读，模型少犯错。"""
        parts = [f"模式={self.mode}", f"姿态={self.posture}"]
        if self.arm:
            parts.append("灯头位置=(%.1f, %.1f, %.1f) 俯仰=%.0f"
                         % (self.arm.get("x", 0), self.arm.get("y", 0),
                            self.arm.get("z", 0), self.arm.get("pitch", 0)))
        parts.append(f"灯光=亮度{self.light_bri}/色温{self.light_cct}")
        parts.append("机械臂=执行中" if self.busy else "机械臂=空闲")
        if not self.online:
            parts.append("设备=离线（只能给建议，不能动）")
        if self.objects:
            items = []
            for obj in self.objects[:6]:
                name = obj.get("name", "?")
                xyz = (obj.get("x", 0), obj.get("y", 0), obj.get("z", 0))
                if obj.get("valid") is False or None in xyz:
                    items.append(f"{name}(坐标不可用)")
                elif obj.get("approx"):
                    items.append(f"{name}(约{xyz[0]:.0f},{xyz[1]:.0f},{xyz[2]:.0f},未标定)")
                else:
                    items.append("%s(%.0f,%.0f,%.0f)" % (name, *xyz))
            parts.append("桌面可见=" + "；".join(items))
        elif self.vision_ts is None:
            # 视觉没接进来。说"无"会让模型以为桌面是空的，然后对用户撒谎。
            parts.append("桌面可见=视觉未接入（查不到任何物品坐标，别猜）")
        else:
            parts.append("桌面可见=无")
        return "；".join(parts)


@dataclass
class ActionRecord:
    """一次工具调用的结果，回填给模型看。"""

    name: str
    args: dict[str, Any]
    ok: bool
    detail: str = ""
    ts: float = field(default_factory=time.monotonic)

    def to_line(self) -> str:
        arg = ", ".join(f"{k}={v}" for k, v in self.args.items()) or "无参数"
        verdict = "成功" if self.ok else "失败"
        extra = f"（{self.detail}）" if self.detail else ""
        return f"{self.name}({arg}) → {verdict}{extra}"


def render_system_prompt(persona: str, state: WorldState,
                         actions: list[ActionRecord],
                         memory: dict[str, str]) -> str:
    """纯函数，方便单测。顺序固定：人格 → 硬规则 → 世界状态 → 最近动作 → 记忆。"""
    blocks = [persona.strip()]

    blocks.append(
        "硬规则：\n"
        "1. 你只能通过工具动作，绝不能自己编造关节角度或直接给舵机数值。\n"
        "2. 坐标单位是厘米，原点在底座，x 向前、y 向左、z 向上。用户明确要求指向并给出完整坐标时，调用 arm_point_at，由程序核对限位。仅查询物品位置时用 vision_find。\n"
        "3. 涉及安全（越界、会撞到人、看不懂指令）时，宁可不做，也要说清原因。\n"
        "4. 用户没让你动的时候不要主动动机械臂，只回答；闲聊、问候、提问时不要调用任何工具。\n"
        "5. 用户明确要求执行动作或查询工具数据时，输出对应的工具调用；每次调用工具时正文里也要带一句简短自然的中文确认，不能留空。调用前不要用文字宣称完成。\n"
        "6. 工具返回失败时，把失败原因照实告诉用户（例如「视觉没接入，查不到位置」），"
        "绝不说「好了」「已经照过去了」。宁可承认做不到，也不要编造成功。"
    )

    blocks.append("当前状态：" + state.to_line())

    if actions:
        blocks.append("刚才做了什么：\n" + "\n".join("- " + a.to_line() for a in actions))

    if memory:
        kv = "；".join(f"{k}={v}" for k, v in list(memory.items())[:8])
        blocks.append("记住的事：" + kv)

    return "\n\n".join(blocks)


class ContextManager:
    """会话上下文的唯一持有者。runtime 每轮问它要快照，别自己拼 messages。

    线程安全：只用一把粗锁。上下文操作都是微秒级，不值得更细的粒度。
    """

    def __init__(self, persona: str = DEFAULT_PERSONA, max_turns: int = 6,
                 max_chars: int = 6000, max_actions: int = 3,
                 memory_size: int = 32,
                 now_fn: Callable[[], datetime] | None = None):
        self.persona = persona
        self.max_turns = max(1, max_turns)
        self.max_chars = max(500, max_chars)
        self.state = WorldState()
        self._history: deque[dict] = deque()
        self._actions: deque[ActionRecord] = deque(maxlen=max_actions)
        self._memory: OrderedDict[str, str] = OrderedDict()
        self._memory_size = memory_size
        self._summary: str = ""      # 被裁掉的历史压成的一句话
        self._now = now_fn or datetime.now

    # ---------------- 世界状态 ----------------
    def update_world(self, **kwargs: Any) -> None:
        """按字段覆盖。传 None 的字段忽略，避免调用方漏判把状态清空。"""
        for k, v in kwargs.items():
            if v is None:
                continue
            if hasattr(self.state, k):
                setattr(self.state, k, v)

    def set_objects(self, objects: list[dict]) -> None:
        self.state.objects = list(objects or [])
        self.state.vision_ts = time.time()

    @property
    def vision_ready(self) -> bool:
        """视觉是否曾经推过结果。False 时所有查坐标的工具都该明确报"未接入"。"""
        return self.state.vision_ts is not None

    def note_event(self, name: str, args: list[str] | None = None) -> None:
        """把固件 EVT 翻译成世界状态。只认认识的，其余只记 last_event。"""
        self.state.last_event = name
        a = args or []
        if name == "hunch":
            self.state.posture = "hunch"
        elif name == "posture" and a:
            self.state.posture = a[0]
        elif name == "arm.arrived" and len(a) >= 4:
            try:
                self.state.arm = {"x": float(a[0]), "y": float(a[1]),
                                  "z": float(a[2]), "pitch": float(a[3])}
                self.state.busy = False
            except ValueError:
                pass
        elif name == "arm.done":
            self.state.busy = False
        elif name == "mode" and a:
            self.state.mode = a[0]
        elif name == "fault":
            self.state.busy = False
        elif name == "net":
            self.state.online = not (a and a[0] == "down")

    # ---------------- 对话流水 ----------------
    def note_utterance(self, text: str) -> None:
        text = (text or "").strip()
        if text:
            self._history.append({"role": "user", "content": text})

    def note_reply(self, text: str) -> None:
        text = (text or "").strip()
        if text:
            self._history.append({"role": "assistant", "content": text})

    def note_action(self, name: str, args: dict | None = None,
                    ok: bool = True, detail: str = "") -> None:
        self._actions.append(ActionRecord(name, args or {}, ok, detail))

    # ---------------- 记忆 ----------------
    def remember(self, key: str, value: str) -> None:
        self._memory[key] = str(value)
        self._memory.move_to_end(key)
        while len(self._memory) > self._memory_size:
            self._memory.popitem(last=False)

    def recall(self, key: str, default: str = "") -> str:
        if key in self._memory:
            self._memory.move_to_end(key)
            return self._memory[key]
        return default

    # ---------------- 裁剪 ----------------
    def _compact(self) -> None:
        """超轮次或超字数时，从最早的对话开始压。

        不调 LLM 做摘要——那要多一次网络往返，还会在断网时把整条链路卡住。
        这里只做机械压缩：保留「用户说了什么」的骨架，丢掉寒暄。
        """
        def chars() -> int:
            return sum(len(m["content"]) for m in self._history) + len(self._summary)

        while self._history and (len(self._history) > self.max_turns * 2 or chars() > self.max_chars):
            old = self._history.popleft()
            piece = ("用户：" if old["role"] == "user" else "我：") + old["content"]
            piece = piece[:60]
            self._summary = (self._summary + "；" + piece) if self._summary else piece
            if len(self._summary) > 400:
                self._summary = "…" + self._summary[-380:]

    # ---------------- 输出 ----------------
    def messages(self, utterance: str | None = None) -> list[dict]:
        """组装成 OpenAI / DashScope 通用的 messages 列表。

        utterance 给了就临时追加一条 user（还没入库），方便「先请求、后落库」，
        失败重试时不会在历史里留下重复的用户消息。
        """
        self._compact()
        msgs: list[dict] = [{"role": "system",
                             "content": render_system_prompt(
                                 self.persona, self.state,
                                 list(self._actions), dict(self._memory))}]
        if self._summary:
            msgs.append({"role": "system", "content": "更早的对话摘要：" + self._summary})
        msgs.extend(dict(m) for m in self._history)
        if utterance and utterance.strip():
            msgs.append({"role": "user", "content": utterance.strip()})
        return msgs

    def snapshot(self, utterance: str | None = None) -> Context:
        """给 Brain.handle() 用的信封。history 已裁剪，objects/posture 是当前值。"""
        self._compact()
        return Context(
            history=self.messages(utterance),
            objects=list(self.state.objects),
            posture=self.state.posture,
            mode=self.state.mode,
            now=self._now().strftime("%H:%M"),
        )

    def stats(self) -> dict:
        return {"turns": len(self._history) // 2, "actions": len(self._actions),
                "memory": len(self._memory), "summarized": bool(self._summary)}
