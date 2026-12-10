"""桌面系 D 与固件世界系 W 之间**唯一**的换算处。

依据 ``docs/坐标系规范.md``：

* **D 系**（对外）：原点在底座旋转轴与桌面的交点，z=0 就是桌面；
* **W 系**（固件）：原点在底座旋转轴与肩关节轴的交点，z=0 比桌面高 ``h``；
* 关系：``p_W = p_D − (0, 0, h)``。

为什么单独一个模块
------------------
换算一旦散落在 runtime / device_link / panel 里，就会出现"某处少减了一个 h"，
表现为灯永远照低十几厘米，而日志里每个数看起来都对。所以只留这一处，
其余代码只调用 ``to_firmware_z`` / ``to_desk_z``，不许自己写 ±h。

``h`` 是实测值，放在 ``settings.yaml`` 的 ``world.desk_height_cm``。
2026-12-10 卷尺手测 **12.0 cm**（原占位 12.5）——**这是粗略值，估计误差 ±0.5cm**，
肩轴中心靠肉眼定位，测不准是正常的。九点标定后若 z 残差呈系统性偏置，
按残差均值回改这个数即可；它只平移不歪斜，不影响 x/y。
"""
from __future__ import annotations

# 兜底值：settings.yaml 缺失/损坏时用 12.0（卷尺手测，±0.5cm，非精密值）。
DEFAULT_DESK_HEIGHT_CM = 12.0

FRAME_DESK = "desk"          # 对外坐标系
FRAME_FIRMWARE = "firmware"  # 固件内部坐标系


def desk_height_cm(cfg: dict | None = None) -> float:
    """从配置读桌面高度 h（cm）。缺失或非法时回落到默认值，不让主循环崩。"""
    try:
        from .config import settings
        v = settings.get(cfg or {}, "world", {}) or {}
        h = float(v.get("desk_height_cm", DEFAULT_DESK_HEIGHT_CM))
    except Exception:                 # 配置损坏不该让整机起不来
        return DEFAULT_DESK_HEIGHT_CM
    return h if h > 0 else DEFAULT_DESK_HEIGHT_CM


def to_firmware_z(z_desk: float, h: float) -> float:
    """桌面系 z → 固件系 z。桌面上一点（z=0）在固件系是 −h。"""
    return round(float(z_desk) - float(h), 3)


def to_desk_z(z_fw: float, h: float) -> float:
    """固件系 z → 桌面系 z。``EVT arm.arrived`` 上报的是固件系，进上下文前转。"""
    return round(float(z_fw) + float(h), 3)


__all__ = ["DEFAULT_DESK_HEIGHT_CM", "FRAME_DESK", "FRAME_FIRMWARE",
           "desk_height_cm", "to_firmware_z", "to_desk_z"]
