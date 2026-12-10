"""视觉 JSON → 给大模型看的「桌面场景描述」，以及云端不可用时的本地兜底动作。

这一层刻意只做纯映射：不 import ``brain``、不碰网络，所以单测不需要 key。
真正的「调模型」在 ``host/vision_brain_demo.py`` 里，边界清楚：
视觉负责说清楚画面里有什么，大模型负责决定灯怎么动。
"""
from __future__ import annotations

from typing import Any

# 人「在做什么」的粗判：手里/眼前出现这些才值得让灯头转过去
FOCUS_ITEMS = ("书", "笔记本电脑", "键盘", "显示器", "电视", "手机")

_STATUS_ZH = {"hunch": "驼背", "upright": "坐直", "unknown": "看不清"}


def _num(value: Any) -> float | None:
    if isinstance(value, bool):
        return None
    if isinstance(value, (int, float)):
        return float(value)
    return None


def _where(item: dict) -> str:
    x, y = _num(item.get("x")), _num(item.get("y"))
    if x is not None and y is not None:
        return f"x={x:.0f}cm y={y:.0f}cm"
    return ""


def describe_scene(payload: dict, *, max_items: int = 8) -> str:
    """把一帧视觉 JSON 压成一句中文，给大模型当「眼睛」。"""
    pose = payload.get("pose") or {}
    if pose.get("present"):
        status = _STATUS_ZH.get(str(pose.get("status") or "unknown"), "看不清")
        scene = f"桌边有人，状态：{status}"
        angle = _num(pose.get("angle"))
        if angle is not None:
            scene += f"（前倾 {angle:.0f}°）"
    else:
        scene = "桌前没人"

    items = [d for d in (payload.get("detections") or [])
             if isinstance(d, dict) and d.get("name")]
    if not items:
        return scene + "；没识别到物品"

    parts = []
    for d in items[:max_items]:
        where = _where(d)
        parts.append(f"{d['name']}({where})" if where else str(d["name"]))
    return scene + "；桌面物品：" + "、".join(parts)


def fallback_action(payload: dict) -> dict:
    """没有云端时的一条规则动作，保证整条链路可演示。

    返回 ``{"tool": 工具名, "args": 参数, "why": 中文原因}``，
    与 ``lamp_host.brain.brain.ToolCall`` 一一对应。
    """
    pose = payload.get("pose") or {}
    items = [d for d in (payload.get("detections") or [])
             if isinstance(d, dict) and d.get("name")]

    if not pose.get("present"):
        return {"tool": "light.preset", "args": {"name": "night"},
                "why": "桌前没人，切夜灯省电"}

    if pose.get("status") == "hunch":
        return {"tool": "light.preset", "args": {"name": "alert"},
                "why": "人在驼背，切提醒灯光"}

    for d in items:
        if d["name"] in FOCUS_ITEMS:
            args: dict[str, Any] = {"target": str(d["name"])}
            x, y = _num(d.get("x")), _num(d.get("y"))
            if x is not None and y is not None:
                args.update(x=x, y=y, z=0.0)
            return {"tool": "arm.point_at", "args": args,
                    "why": f"主人在用{d['name']}，把灯头转过去"}

    return {"tool": "light.preset", "args": {"name": "neutral"},
            "why": "看不出明确任务，保持中性光"}


__all__ = ["FOCUS_ITEMS", "describe_scene", "fallback_action"]
