"""I3 大模型控制接口。

原则：LLM 只输出「调哪个工具、什么参数」，绝不输出原始舵机位置。
坐标到关节的换算、限位保护都在固件里做，这里只做工具分发和越界拦截。

云端统一走阿里系（百炼 DashScope + 智能语音交互）。
"""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import Any, Protocol

from .context import Context


@dataclass
class ToolCall:
    name: str
    args: dict[str, Any] = field(default_factory=dict)


@dataclass
class Plan:
    calls: list[ToolCall] = field(default_factory=list)
    reply: str = ""
    confidence: float = 1.0


class Brain(Protocol):
    def handle(self, utterance: str, ctx: Context) -> Plan: ...


# 固件 ActionLibrary.cpp 里的真实动作名（顺序一致）。schema、校验、面板共用这一份。
ARM_ACTIONS: tuple[str, ...] = (
    "home", "nod", "shake", "look_l", "look_r", "look_c",
    "alert", "greet", "sigh", "sleep", "breathe", "near",
)

ARM_ACTION_REPLIES: dict[str, str] = {
    "home": "好，回待机位了。", "nod": "好，我点个头。", "shake": "好，我摇摇头。",
    "look_l": "好，我向左看。", "look_r": "好，我向右看。", "look_c": "好，回正前方了。",
    "alert": "注意坐姿，该挺直背了。", "greet": "你好呀，我打个招呼。",
    "sigh": "唉，我先歇一会儿。", "sleep": "好，我先休眠了。",
    "breathe": "我进入呼吸待机。", "near": "好，灯头照向桌面。",
}

import re
import unicodedata

# 动作口令的确定性匹配。语音识别结果常带口头前缀/语气词，模型在多轮之后也
# 会"以为刚做过"而只回文字不调工具；明确的动作口令直接映射到固件动作名，
# 不依赖云端模型发挥。顺序很重要：先匹配更具体的词。
_ACTION_RULES: tuple[tuple[str, re.Pattern[str]], ...] = (
    ("nod", re.compile(r"点(?:一)?(?:个|下)?头|点点头|点头|动一下|动一动|动动|动起来|活动一下|晃一下|晃一晃")),
    ("shake", re.compile(r"摇(?:一)?(?:个|下)?头|摇摇头|摇头")),
    ("look_l", re.compile(r"向左看|往左看|左转|向左转|看左边|看左面|往左边")),
    ("look_r", re.compile(r"向右看|往右看|右转|向右转|看右边|看右面|往右边")),
    ("look_c", re.compile(r"回正|看前面|看正前方|回正前方|转回来|回到中间|回中")),
    ("home", re.compile(r"回待机|回待机位|回原位|回位|复位|归位|回家|回中间待机")),
    ("greet", re.compile(r"打招呼|打个招呼|挥挥手|挥手|问个好")),
    ("alert", re.compile(r"提醒我|提醒一下|驼背提醒|坐姿提醒")),
    ("sigh", re.compile(r"叹气|叹口气")),
    ("sleep", re.compile(r"休眠|睡觉|睡眠")),
    ("breathe", re.compile(r"呼吸待机|呼吸模式|呼吸一下|进入呼吸")),
    ("near", re.compile(r"照桌面|照一下桌面|照桌子|照近点|照近一点|近一点|照近处")),
)
_ACTION_PREFIX = re.compile(
    r"^(?:小灯小灯|小灯|我现在|现在|请你|请|你|帮我|给我|快点|快|来|麻烦你|麻烦)+")
_ACTION_SKIP = re.compile(
    r"不要|不用|别动|别点|别摇|别转|停止|取消|为什么|怎么|什么|会不会|会不|"
    r"如果|假设|比如|例如|是什么意思|什么意思|什么是")


def match_action_command(utterance: str) -> str | None:
    """把明确的动作口令映射成固件动作名；聊天/否定/疑问句返回 None。"""
    raw = unicodedata.normalize("NFKC", str(utterance or "")).strip()
    if not raw or len(raw) > 30 or _ACTION_SKIP.search(raw):
        return None
    core = re.sub(r"[\s，。！!？?、,.~～…]+", "", raw)
    core = _ACTION_PREFIX.sub("", core)
    best: tuple[str, int, int] | None = None
    for name, pattern in _ACTION_RULES:
        m = pattern.search(core)
        if not m:
            continue
        key = (name, m.start(), len(m.group(0)))
        if best is None or (key[1], -key[2]) < (best[1], -best[2]):
            best = key
    return best[0] if best else None


# 工具表：name -> 参数说明。同时用于 LLM 的 function calling 声明和本地校验。
TOOLS: dict[str, dict] = {
    "arm.point_at": {"target": "物品名", "x": "cm", "y": "cm", "z": "cm",
                     "desc": "把灯头指向某个物品或坐标"},
    "arm.action": {"name": "动作名（见 actions）", "desc": "播放一个命名动作"},
    "arm.home": {"desc": "回到待机位"},
    "light.set": {"brightness": "0-100", "cct": "0-100", "desc": "调亮度和色温"},
    "light.preset": {"name": "night/warm/neutral/focus/alert", "desc": "套用灯光预设"},
    "vision.find": {"item": "物品名", "desc": "查物品在桌面的位置，不动作"},
    "vision.describe": {"desc": "描述当前桌面"},
    "memory.recall": {"key": "键名", "desc": "读上下文记忆"},
}


# ---------------------------------------------------------------- 工具 schema
#
# 给 function calling 用的声明。注意 DashScope / OpenAI 的函数名只允许
# [a-zA-Z0-9_-]，点号会被服务端拒掉，所以对外一律把 "arm.point_at" 写成
# "arm_point_at"，解析回来时再映射（见 API_NAME_MAP）。

TOOL_SCHEMAS: list[dict] = [
    {"type": "function", "function": {
        "name": "arm_point_at",
        "description": "执行灯头指向动作。用户给出完整 x、y、z 时使用该坐标。指向物品时可传已知物品名 target。只查询时用 vision_find",
        "parameters": {"type": "object", "properties": {
            "target": {"type": "string", "description": "物品名，如 书/杯子/键盘；不知道坐标时用它"},
            "x": {"type": "number", "description": "桌面前后方向，厘米，0 在底座正下方"},
            "y": {"type": "number", "description": "左右方向，厘米，左为正"},
            "z": {"type": "number", "description": "离桌面高度，厘米"},
            "pitch": {"type": "number", "description": "可选的灯头俯仰角，度"},
        }, "required": []}}},
    {"type": "function", "function": {
        "name": "arm_action",
        "description": "播放一个预设机械臂动作。只有用户明确要求做动作时调用；可用动作：" + "、".join(ARM_ACTIONS),
        "parameters": {"type": "object", "properties": {
            "name": {"type": "string", "enum": list(ARM_ACTIONS),
                     "description": "动作名，必须是枚举里的一个"},
        }, "required": ["name"]}}},
    {"type": "function", "function": {
        "name": "arm_home",
        "description": "机械臂回到待机位并切到空闲模式",
        "parameters": {"type": "object", "properties": {}, "required": []}}},
    {"type": "function", "function": {
        "name": "light_set",
        "description": "直接设定灯光亮度和色温",
        "parameters": {"type": "object", "properties": {
            "brightness": {"type": "integer", "minimum": 0, "maximum": 100},
            "cct": {"type": "integer", "minimum": 0, "maximum": 100,
                    "description": "0 最暖，100 最冷"},
        }, "required": ["brightness"]}}},
    {"type": "function", "function": {
        "name": "light_preset",
        "description": "套用灯光预设：night 夜灯、warm 暖光、neutral 中性、focus 专注、alert 提醒",
        "parameters": {"type": "object", "properties": {
            "name": {"type": "string", "enum": ["night", "warm", "neutral", "focus", "alert"]},
        }, "required": ["name"]}}},
    {"type": "function", "function": {
        "name": "vision_find",
        "description": "查某个物品在桌面的位置，只返回坐标，不动机械臂",
        "parameters": {"type": "object", "properties": {
            "item": {"type": "string"},
        }, "required": ["item"]}}},
    {"type": "function", "function": {
        "name": "vision_describe",
        "description": "描述当前桌面有什么、人在不在、姿态如何",
        "parameters": {"type": "object", "properties": {}, "required": []}}},
    {"type": "function", "function": {
        "name": "memory_recall",
        "description": "读一条之前记住的偏好或事实，如 主人叫什么、习惯的亮度",
        "parameters": {"type": "object", "properties": {
            "key": {"type": "string"},
        }, "required": ["key"]}}},
]

API_NAME_MAP: dict[str, str] = {s["function"]["name"]: s["function"]["name"].replace("_", ".", 1)
                                for s in TOOL_SCHEMAS}


def api_name_to_tool(api_name: str) -> str:
    """arm_point_at -> arm.point_at；未知的原样返回，交给上层报错。"""
    return API_NAME_MAP.get(api_name, api_name)


class StubBrain:
    """不接云端也能跑通链路的假实现。S03 之前所有人用这个联调。"""

    _ALIASES = {"点个头": "点头", "点下头": "点头", "摇摇头": "摇头",
                "亮一点": "亮一点", "调亮": "亮一点", "调暗": "暗一点"}

    def __init__(self) -> None:
        self._rules = [
            ("亮一点", [ToolCall("light.set", {"brightness": 80, "cct": 50})], "好的，调亮了。"),
            ("暗一点", [ToolCall("light.set", {"brightness": 30, "cct": 50})], "好的，暗一点。"),
            ("暖", [ToolCall("light.preset", {"name": "warm"})], "换成暖光了。"),
            ("冷", [ToolCall("light.preset", {"name": "focus"})], "换成冷光了。"),
            ("点头", [ToolCall("arm.action", {"name": "nod"})], "嗯。"),
            ("摇头", [ToolCall("arm.action", {"name": "shake"})], "不太行。"),
        ]

    def handle(self, utterance: str, ctx: Context) -> Plan:
        text = utterance
        for alias, canon in self._ALIASES.items():   # 演示时大家爱说"点个头"
            text = text.replace(alias, canon)
        for kw, calls, reply in self._rules:
            if kw in text:
                return Plan(calls=calls, reply=reply, confidence=0.9)
        return Plan(calls=[], reply="这个我还不会，等我接上大模型。", confidence=0.2)
