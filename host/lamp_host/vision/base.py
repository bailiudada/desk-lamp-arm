"""S02 的骨架：检测接口 + 驼背判定。

这里只放「不依赖模型」的部分，S02 拿模型来填空即可：

* ``Detector`` —— 协议，实现 ``detect(frame)`` 就行，用 YOLO 还是别的不管；
* ``NullDetector`` —— 没装模型时的空实现，让整条链路先跑起来；
* ``HunchMonitor`` —— 驼背判定：角度 + 持续时间 + 冷却，**纯逻辑，已有单测**；
* ``pixel_to_desk`` —— 像素到桌面坐标的近似换算，等标定后替换。

分工边界：模型推理是 S02 的活，但「什么时候算驼背、多久提醒一次、提醒完冷却多久」
是产品规则，属于框架，先定死，免得后面各写一套。
"""
from __future__ import annotations

import time
from dataclasses import dataclass, field
from typing import Protocol, Sequence


@dataclass
class Detection:
    """一个检测结果。坐标统一用桌面坐标系（厘米），和固件 pose 一致。"""

    name: str
    conf: float = 0.0
    box: tuple[int, int, int, int] | None = None   # x1, y1, x2, y2（像素）
    x: float = 0.0
    y: float = 0.0
    z: float = 0.0

    def to_dict(self) -> dict:
        return {"name": self.name, "conf": round(self.conf, 3),
                "x": round(self.x, 1), "y": round(self.y, 1), "z": round(self.z, 1)}


class Detector(Protocol):
    def detect(self, frame) -> list[Detection]: ...
    def close(self) -> None: ...


class NullDetector:
    """永远返回空。没装模型、或者只想调语音/面板时用它。"""

    def detect(self, frame) -> list[Detection]:
        return []

    def close(self) -> None:
        pass


class HunchMonitor:
    """驼背判定。

    三个参数决定行为，全部来自 ``settings.yaml`` 的 ``vision`` 段：

    * ``angle_deg``：颈部前倾超过多少度算驼背（默认 25°）
    * ``hold_s``：持续多久才提醒（默认 3s，防抖，避免低头捡笔就提醒）
    * ``cooldown_s``：提醒后多久内不再重复（默认 30s）

    为什么不用「冷却从 0 计时」：上电时如果人已经驼着，冷却计时还没开始，
    第一句提醒会被吃掉。所以用 ``alerted_once`` 标记，第一次该提醒就提醒。
    """

    def __init__(self, angle_deg: float = 25.0, hold_s: float = 3.0,
                 cooldown_s: float = 30.0):
        self.angle_deg = float(angle_deg)
        self.hold_s = float(hold_s)
        self.cooldown_s = float(cooldown_s)
        self._since: float | None = None     # 开始驼背的时刻
        self._last_fire: float = 0.0
        self.alerted_once = False
        self.count = 0

    def update(self, angle: float | None, now: float | None = None) -> bool:
        """喂一个颈部前倾角，返回「现在该不该提醒」。

        ``angle=None`` 表示这帧没检测到人（走开了），按"坐直"处理，计时清零。
        """
        now = time.monotonic() if now is None else now

        if angle is None or angle < self.angle_deg:
            self._since = None
            return False

        if self._since is None:
            self._since = now
            return False                     # 刚低头，先开始计时

        if now - self._since < self.hold_s:
            return False                     # 还没到时长

        if self.alerted_once and (now - self._last_fire) < self.cooldown_s:
            return False                     # 冷却中

        self._last_fire = now
        self.alerted_once = True
        self.count += 1
        return True

    def reset(self) -> None:
        self._since = None
        self._last_fire = 0.0
        self.alerted_once = False

    @property
    def hunched(self) -> bool:
        return self._since is not None


def pixel_to_desk(px: float, py: float, frame_w: int, frame_h: int,
                  span_cm: float = 40.0, near_cm: float = 5.0) -> tuple[float, float]:
    """像素 → 固件桌面坐标 **(x, y)** 的近似换算（线性拉伸），标定前先跑通链路。

    * ``x`` 向前（远离人），画面**上方**更远；
    * ``y`` 向左为正，画面**左侧**是 +y —— 与固件 ``pose x y z`` 同向；
    * 画面下沿是离人最近的边（``near_cm``）。

    假设摄像头正对桌面、桌面是平面。真实标定要做四点单应
    （``cv2.getPerspectiveTransform``），S02 拿到安装尺寸后替换本函数，
    **不要**在别处再写一套换算——坐标系只允许有一个出处。
    """
    if frame_w <= 0 or frame_h <= 0:
        return 0.0, 0.0
    x = near_cm + (1.0 - py / frame_h) * span_cm
    y = (0.5 - px / frame_w) * span_cm
    return round(x, 1), round(y, 1)


def detections_to_ctx(dets: Sequence[Detection]) -> list[dict]:
    """转成 ``ContextManager.set_objects()`` 要的形状。"""
    return [d.to_dict() for d in dets]
