"""I3 大模型控制接口。

原则：LLM 只输出「调哪个工具、什么参数」，绝不输出原始舵机位置。
坐标到关节的换算、限位保护都在固件里做，这里只做工具分发和越界拦截。

云端统一走阿里系（百炼 DashScope + 智能语音交互），
但 provider 保留在配置里，换供应商只改 yaml。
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
        "description": "播放一个预设动作，如 nod 点头、shake 摇头、wave 招手、point 指向",
        "parameters": {"type": "object", "properties": {
            "name": {"type": "string", "description": "动作名，见动作库"},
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
