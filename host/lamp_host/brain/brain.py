"""运行时执行计划与固件动作清单。"""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import Any


@dataclass
class ToolCall:
    name: str
    args: dict[str, Any] = field(default_factory=dict)


@dataclass
class Plan:
    calls: list[ToolCall] = field(default_factory=list)
    reply: str = ""
    confidence: float = 1.0


# 固件动作名、面板标题、面板分组和语音提示词。面板与模型只从这里生成动作列表。
_ACTIONS = (
    ("home", "回零点", "姿态", "回零"),
    ("nod", "点头", "互动", None),
    ("shake", "摇头", "互动", None),
    ("look_l", "向左看", "互动", None),
    ("look_r", "向右看", "互动", None),
    ("look_c", "回正前方", "互动", "回正"),
    ("alert", "驼背提醒", "场景", "坐姿提示"),
    ("greet", "打招呼", "互动", None),
    ("sigh", "低头叹气", "场景", "叹气"),
    ("sleep", "收臂休眠", "场景", "休眠"),
    ("breathe", "呼吸待机", "场景", "循环呼吸"),
    ("near", "照桌面", "场景", "照近处桌面"),
)
ARM_ACTIONS = {name: label for name, label, _, _ in _ACTIONS}
ACTION_LIST = [dict(name=name, label=label, group=group) for name, label, group, _ in _ACTIONS]
LABELS = {name: voice or label for name, label, _, voice in _ACTIONS}
LABELS["sajiao"] = "撒娇，摇头再点头"


def brain_status(brain) -> dict:
    primary = getattr(brain, "primary", None)
    return {
        "mode": "cloud" if primary is not None else "manual",
        "model": getattr(primary, "model", ""),
        "degraded": bool(getattr(brain, "degraded", False)),
        "last_error": str(getattr(brain, "last_error", "") or "")[:400],
    }
