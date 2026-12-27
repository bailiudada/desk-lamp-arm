"""维护面板世界状态及工具执行记录。对话历史由 CloudAgent 统一管理。"""
from __future__ import annotations

import time
from collections import deque
from dataclasses import dataclass, field
from typing import Any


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
        """面板与视觉诊断使用的单行摘要。"""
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
    """记录单个执行步骤的结果。"""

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


class ContextManager:
    def __init__(self, max_actions: int = 3):
        self.state = WorldState()
        self._actions: deque[ActionRecord] = deque(maxlen=max_actions)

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

    def clear_objects(self) -> None:
        """视觉结果过期或视觉进程退出：清空物品并把视觉退回「未接入」。

        不能留着旧坐标——模型会拿几秒前的数据去照准。
        """
        self.state.objects = []
        self.state.vision_ts = None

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
    def note_action(self, name: str, args: dict | None = None,
                    ok: bool = True, detail: str = "") -> ActionRecord:
        record = ActionRecord(name, args or {}, ok, detail)
        self._actions.append(record)
        return record
