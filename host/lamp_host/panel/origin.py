"""把桌面坐标系的原点和三根坐标轴投影到彩色画面像素坐标。

外参 ``calib/latest_T.json`` 里的 ``T`` 把相机系（mm）变成桌面系（cm，z 已经减过 h，
见 ``vision/depth.py`` 的 ``Calib.transform``）；反过来用 ``inv(T)`` 恢复相机系点，
再用同一份文件里的彩色内参 ``color_intrinsics``（A4 自标定产物）做针孔投影。

投影结果放在叠加数据的 ``origin`` 字段里，画成「原点 + X/Y/Z 三根 8cm 箭头」，
让画面里一眼看出桌面坐标原点到底落在哪（底座轴∩桌面）。
"""
from __future__ import annotations

import json
import math
from pathlib import Path
from typing import Any

AXIS_LEN_CM = 8.0


def load_origin(calib_path: str | Path, axis_len_cm: float = AXIS_LEN_CM) -> dict[str, Any] | None:
    """返回 ``{origin, x, y, z, label, length_cm}``（像素坐标）；缺文件/缺内参时返回 None。"""
    try:
        data = json.loads(Path(calib_path).read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return None
    if not isinstance(data, dict):
        return None
    T = data.get("T")
    ci = data.get("color_intrinsics")
    if not isinstance(T, list) or len(T) != 4 or not isinstance(ci, dict):
        return None
    try:
        fx, fy = float(ci["fx"]), float(ci["fy"])
        cx, cy = float(ci["cx"]), float(ci["cy"])
        h = float(data.get("desk_height_cm", 12.0))
        import numpy as np
        inv = np.linalg.inv(np.asarray(T, dtype=np.float64))
    except (KeyError, TypeError, ValueError, Exception):
        return None
    if not all(math.isfinite(v) for v in (fx, fy, cx, cy, h)) or fx <= 0 or fy <= 0:
        return None

    def proj(x: float, y: float, z: float) -> list[float] | None:
        # T.transform: p_desk = T @ [Xmm, Ymm, Zmm, 1]（cm，z 再减 h）
        p = inv @ np.asarray([x, y, z + h, 1.0], dtype=np.float64)
        Z = float(p[2])
        if Z <= 1e-6:
            return None
        return [round(fx * float(p[0]) / Z + cx, 1),
                round(fy * float(p[1]) / Z + cy, 1)]

    origin = proj(0.0, 0.0, 0.0)
    px = proj(axis_len_cm, 0.0, 0.0)
    py = proj(0.0, axis_len_cm, 0.0)
    pz = proj(0.0, 0.0, axis_len_cm)
    if origin is None or px is None or py is None or pz is None:
        return None
    return {
        "origin": origin,
        "x": px,
        "y": py,
        "z": pz,
        "length_cm": float(axis_len_cm),
        "label": "原点(0,0,0)·底座轴∩桌面",
    }
