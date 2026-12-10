"""S02 深度融合：深度图 + 内参 → 三维点 / 桌面高度。

相机 SDK（Orbbec / OpenNI2）只负责交出一帧 ``DepthFrame``；本模块纯 numpy，
单测不需要相机。坐标与固件 ``pose x y z`` 一致：x 向前、y 向左、z 向上，单位 cm。

Astra Pro 的深度是 uint16 毫米、0 = 无效；金属/玻璃/深色常成片空洞，
所以框内取有效像素中位数，不要用单点读数。
"""
from __future__ import annotations

import json
import math
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Sequence

try:  # CI 不装 numpy：模块要能 import，用到时再报错
    import numpy as np
except ModuleNotFoundError:  # pragma: no cover
    np = None  # type: ignore[assignment]


@dataclass(frozen=True)
class Intrinsics:
    """相机内参（像素）。"""

    fx: float
    fy: float
    cx: float
    cy: float
    width: int = 0
    height: int = 0


@dataclass
class DepthFrame:
    """一帧对齐到 RGB 的深度图。``depth_mm`` 为 (H, W) uint16、单位 mm。"""

    depth_mm: Any
    intr: Intrinsics
    ts: float = 0.0


def _numpy():
    if np is None:
        raise RuntimeError("深度融合需要 numpy：python -m pip install numpy")
    return np


def sample_depth(depth_mm: Any, box: Sequence[float], *, max_mm: float = 8000.0,
                 min_valid: int = 3, step: int = 2) -> float | None:
    """取框内（内缩 15%）有效深度中位数，mm；有效点太少返回 None。"""
    np_ = _numpy()
    if depth_mm is None or box is None or len(box) != 4:
        return None
    h, w = depth_mm.shape[:2]
    x1, y1, x2, y2 = (float(v) for v in box)
    inset_x, inset_y = (x2 - x1) * 0.15, (y2 - y1) * 0.15
    x1, x2 = int(max(0, round(x1 + inset_x))), int(min(w, round(x2 - inset_x)))
    y1, y2 = int(max(0, round(y1 + inset_y))), int(min(h, round(y2 - inset_y)))
    if x2 - x1 < 1 or y2 - y1 < 1:
        return None
    region = np_.asarray(depth_mm[y1:y2:step, x1:x2:step], dtype=np_.float32)
    valid = region[(region > 0) & (region < max_mm)]
    if valid.size < min_valid:
        return None
    return float(np_.median(valid))


def camera_point(u: float, v: float, z_mm: float, intr: Intrinsics) -> tuple[float, float, float]:
    """像素 + 深度 → 相机系 (X 右, Y 下, Z 前)，单位 mm。"""
    if z_mm <= 0:
        raise ValueError("深度必须 > 0")
    return ((u - intr.cx) * z_mm / intr.fx,
            (v - intr.cy) * z_mm / intr.fy,
            float(z_mm))


def desk_point(u: float, v: float, z_mm: float, intr: Intrinsics, *,
               mount_height_cm: float = 55.0, tilt_deg: float = 0.0
               ) -> tuple[float, float, float]:
    """像素 + 深度 → 桌面系 (x 向前 cm, y 向左 cm, 高度 cm)。

    假设相机光轴水平时朝前、并向下俯 ``tilt_deg``，光心离桌面 ``mount_height_cm``。
    所以高度 = 安装高度 − 该点在相机下方多少；标定出四点单应后 x/y 以标定为准，
    这里的高度仍然有效（桌面是水平面这一前提不变）。
    """
    xc, yc, zc = camera_point(u, v, z_mm, intr)
    t = math.radians(tilt_deg)
    y_world = -(yc * math.cos(t) + zc * math.sin(t))   # 向上为正
    z_world = zc * math.cos(t) - yc * math.sin(t)      # 向前为正
    height_cm = mount_height_cm + y_world / 10.0
    forward_cm = z_world / 10.0
    lateral_cm = -xc / 10.0                            # 固件 y 向左
    return (round(forward_cm, 1), round(lateral_cm, 1), round(height_cm, 1))


class DeskCalibration:
    """桌面四点单应：像素 (u, v) → 桌面 (x, y) cm。

    ``tools/calibrate_desk.py`` 点击桌面四角后生成 JSON，配置里填路径即可。
    """

    def __init__(self, homography: Any):
        h = _numpy().asarray(homography, dtype=float)
        if h.shape != (3, 3) or not _numpy().isfinite(h).all():
            raise ValueError("单应矩阵必须是 3x3 有限数")
        self.homography = h

    @classmethod
    def from_points(cls, pts_px: Sequence[Sequence[float]],
                    pts_cm: Sequence[Sequence[float]]) -> "DeskCalibration":
        """最少 4 组对应点，直接线性变换（DLT）。"""
        np_ = _numpy()
        if len(pts_px) < 4 or len(pts_px) != len(pts_cm):
            raise ValueError("至少 4 组对应点，且数量一致")
        rows = []
        for (u, v), (x, y) in zip(pts_px, pts_cm):
            rows.append([u, v, 1, 0, 0, 0, -x * u, -x * v, -x])
            rows.append([0, 0, 0, u, v, 1, -y * u, -y * v, -y])
        _, _, vt = np_.linalg.svd(np_.asarray(rows, dtype=float))
        h = vt[-1].reshape(3, 3)
        if abs(h[2, 2]) > 1e-12:
            h = h / h[2, 2]
        return cls(h)

    def to_desk(self, u: float, v: float) -> tuple[float, float]:
        np_ = _numpy()
        p = self.homography @ np_.array([u, v, 1.0])
        if abs(p[2]) < 1e-9:
            raise ValueError("点落在单应灭线上，无法换算")
        return (round(float(p[0] / p[2]), 1), round(float(p[1] / p[2]), 1))

    # ---- 存取 ----
    def to_dict(self) -> dict:
        return {"homography": self.homography.tolist()}

    @classmethod
    def from_dict(cls, data: dict) -> "DeskCalibration":
        return cls(data["homography"])

    def save(self, path: str | Path) -> Path:
        p = Path(path)
        p.parent.mkdir(parents=True, exist_ok=True)
        p.write_text(json.dumps(self.to_dict(), ensure_ascii=False, indent=2) + "\n",
                     encoding="utf-8")
        return p

    @classmethod
    def load(cls, path: str | Path) -> "DeskCalibration":
        return cls.from_dict(json.loads(Path(path).read_text(encoding="utf-8")))


def load_calibration(path: str | Path | None) -> DeskCalibration | None:
    """配置里的 calib 路径为空/文件不存在时返回 None（回退 pixel_to_desk）。"""
    if not path:
        return None
    p = Path(path)
    if not p.exists():
        return None
    return DeskCalibration.load(p)
