"""坐标时间稳定化：给灯座用的「多帧中位数 + 波动判定」。

深度坐标单帧会受检测框抖动 / 深度噪声影响，可能有 ±几 cm 的跳变。
按跟踪 id 维护一个时间滑窗内的坐标样本：

* x / y / z 取窗口内样本的中位数（抗离群）
* ``std_cm`` = 三轴总体标准差的最大值（离散度，越小越稳）
* ``stable`` = 样本数 >= ``min_samples`` 且 ``std_cm`` <= ``max_std_cm``

建议灯座照准 / 闭环只使用 ``stable=true`` 的坐标；未稳定时仍返回当前中位数，
方便画面显示与调试。纯 Python 实现（CI 不装 numpy 也能跑）。
"""
from __future__ import annotations

import math
from typing import Any


def _median(values: list[float]) -> float:
    s = sorted(values)
    n = len(s)
    if n % 2 == 1:
        return s[n // 2]
    return 0.5 * (s[n // 2 - 1] + s[n // 2])


def _pstdev(values: list[float]) -> float:
    n = len(values)
    if n <= 1:
        return 0.0
    mean = sum(values) / n
    var = sum((v - mean) ** 2 for v in values) / n
    return math.sqrt(var)


class CoordinateStabilizer:
    """按 id 维护坐标时间窗，返回中位数与稳定标记。"""

    def __init__(self, window_s: float = 1.5, min_samples: int = 8,
                 max_std_cm: float = 2.0):
        self.window_s = max(0.05, float(window_s))
        self.min_samples = max(1, int(min_samples))
        self.max_std_cm = float(max_std_cm)
        self._buf: dict[Any, list[tuple[float, float, float, float]]] = {}
        self._last_seen: dict[Any, float] = {}

    def reset(self) -> None:
        """清空所有跟踪历史（换场景 / 重新标定后调用）。"""
        self._buf.clear()
        self._last_seen.clear()

    def _prune(self, t: float) -> None:
        cutoff = t - self.window_s
        for key in list(self._buf):
            samples = [s for s in self._buf[key] if s[0] >= cutoff]
            if samples:
                self._buf[key] = samples
            else:
                self._buf.pop(key, None)
        keep = max(10.0, 4.0 * self.window_s)
        for key in list(self._last_seen):
            if t - self._last_seen[key] > keep:
                self._last_seen.pop(key, None)
                self._buf.pop(key, None)

    def update(self, obj_id: Any, x, y, z, now: float) -> dict[str, Any]:
        """喂入一帧坐标（cm）；返回 ``x/y/z, n_samples, std_cm, stable``。

        坐标为空（None）时不入窗，返回 ``{"stable": False}``。
        """
        t = float(now)
        self._prune(t)
        if x is None or y is None or z is None:
            return {"stable": False}
        buf = self._buf.setdefault(obj_id, [])
        buf.append((t, float(x), float(y), float(z)))
        buf[:] = [s for s in buf if s[0] >= t - self.window_s]
        self._last_seen[obj_id] = t
        xs = [s[1] for s in buf]
        ys = [s[2] for s in buf]
        zs = [s[3] for s in buf]
        std = max(_pstdev(xs), _pstdev(ys), _pstdev(zs))
        n = len(buf)
        return {
            "x": round(_median(xs), 1),
            "y": round(_median(ys), 1),
            "z": round(_median(zs), 1),
            "n_samples": n,
            "std_cm": round(std, 2),
            "stable": bool(n >= self.min_samples and std <= self.max_std_cm),
        }
