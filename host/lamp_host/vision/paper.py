"""A4 纸面坐标系：像素 → 纸面坐标（cm）。纯 Python，不依赖 numpy/cv2。

坐标系定义
----------
- 原点 = A4 纸（29.7 × 21.0 cm）的中心；
- x 轴正方向 = 长边方向（P0 → P1），范围 -14.85 … +14.85 cm；
- y 轴正方向 = 短边方向（P0 → P3），范围 -10.5 … +10.5 cm；
- 单位 cm（与仓库桌面系习惯一致）。

四个角点的像素顺序（沿纸边绕一圈，不能交叉）::

    P0(-14.85,-10.5) ──→ P1(+14.85,-10.5)     ← 长边 = x 轴
        │                     │
        │                     │               短边 = y 轴
        ↓                     ↓
    P3(-14.85,+10.5)      P2(+14.85,+10.5)

手机平放在纸上时，把检测框中心像素投到纸面，就得到手机在纸面上的 ``(x, y)``。
纸面标定来自 4 对点（像素 ↔ 纸面 cm）的射影变换，标定一次即可，相机挪动后要重标。
"""
from __future__ import annotations

import json
import math
from pathlib import Path

PAPER_LONG_CM = 29.7
PAPER_SHORT_CM = 21.0
PAPER_CORNERS_CM = (
    (-14.85, -10.5),   # P0
    (14.85, -10.5),    # P1：P0→P1 是长边，即 x 轴正方向
    (14.85, 10.5),     # P2
    (-14.85, 10.5),    # P3：P0→P3 是短边，即 y 轴正方向
)
CORNER_TIPS = (
    "P0：纸张一角（x 负、y 负）",
    "P1：沿长边走到另一端（x 正方向）",
    "P2：沿短边走到对角（x 正、y 正）",
    "P3：回到起点所在短边的另一端（y 正方向）",
)


# ---------------------------------------------------------------- 射影变换
def _solve_linear(a: list[list[float]], b: list[float]) -> list[float]:
    """高斯消元解 n×n 线性方程组（带部分选主元）。"""
    n = len(b)
    m = [list(map(float, a[i])) + [float(b[i])] for i in range(n)]
    for col in range(n):
        piv = max(range(col, n), key=lambda r: abs(m[r][col]))
        if abs(m[piv][col]) < 1e-12:
            raise ValueError("homography 退化：四点共线或重合")
        if piv != col:
            m[col], m[piv] = m[piv], m[col]
        pv = m[col][col]
        for r in range(col + 1, n):
            f = m[r][col] / pv
            if f:
                for c in range(col, n + 1):
                    m[r][c] -= f * m[col][c]
    x = [0.0] * n
    for r in range(n - 1, -1, -1):
        s = m[r][n] - sum(m[r][c] * x[c] for c in range(r + 1, n))
        x[r] = s / m[r][r]
    return x


def homography(src, dst) -> tuple[float, ...]:
    """4 组对应点 ``(u,v) → (x,y)`` 的 3×3 射影变换，返回 9 元组（末位固定为 1）。"""
    src = [(float(u), float(v)) for u, v in src]
    dst = [(float(x), float(y)) for x, y in dst]
    if len(src) != 4 or len(dst) != 4:
        raise ValueError("homography 需要 4 组对应点")
    a: list[list[float]] = []
    b: list[float] = []
    for (u, v), (x, y) in zip(src, dst):
        a.append([u, v, 1.0, 0.0, 0.0, 0.0, -x * u, -x * v])
        b.append(x)
        a.append([0.0, 0.0, 0.0, u, v, 1.0, -y * u, -y * v])
        b.append(y)
    h = _solve_linear(a, b)
    return (h[0], h[1], h[2], h[3], h[4], h[5], h[6], h[7], 1.0)


def apply_homography(h, u: float, v: float) -> tuple[float, float]:
    """把点 ``(u,v)`` 经变换 h 映射到 ``(x,y)``。"""
    d = h[6] * float(u) + h[7] * float(v) + h[8]
    if abs(d) < 1e-12:
        raise ValueError("点在无穷远（分母为 0）")
    return ((h[0] * u + h[1] * v + h[2]) / d,
            (h[3] * u + h[4] * v + h[5]) / d)


def _cross(o, a, b) -> float:
    return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])


def _check_order(corners):
    pts = [(float(u), float(v)) for u, v in corners]
    if len(pts) != 4:
        raise ValueError("需要 4 个角点（P0/P1/P2/P3）")
    signs = [_cross(pts[i], pts[(i + 1) % 4], pts[(i + 2) % 4]) for i in range(4)]
    if not (all(s > 0 for s in signs) or all(s < 0 for s in signs)):
        raise ValueError("角点必须沿纸边绕一圈依次点击（P0→P1→P2→P3），不能交叉或乱序")
    return pts


class PaperCalibration:
    """一张 A4 纸的像素角点及其到纸面 cm 坐标的映射。"""

    def __init__(self, corners_px, *, long_cm: float = PAPER_LONG_CM,
                 short_cm: float = PAPER_SHORT_CM):
        self.corners_px = _check_order(corners_px)
        self.long_cm = float(long_cm)
        self.short_cm = float(short_cm)
        half_l, half_s = self.long_cm / 2.0, self.short_cm / 2.0
        self.corners_cm = [
            (-half_l, -half_s), (half_l, -half_s),
            (half_l, half_s), (-half_l, half_s),
        ]
        self._px_to_paper = homography(self.corners_px, self.corners_cm)
        self._paper_to_px = homography(self.corners_cm, self.corners_px)

    def to_paper(self, u: float, v: float) -> tuple[float, float]:
        """像素 → 纸面 cm（原点纸中心；x 沿长边 P0→P1，y 沿短边 P0→P3）。"""
        return apply_homography(self._px_to_paper, u, v)

    def to_pixel(self, x: float, y: float) -> tuple[float, float]:
        """纸面 cm → 像素。"""
        return apply_homography(self._paper_to_px, x, y)

    def contains(self, x: float, y: float, tol_cm: float = 0.0) -> bool:
        """纸面坐标是否落在纸内（可给一点容差）。"""
        return (abs(x) <= self.long_cm / 2.0 + tol_cm
                and abs(y) <= self.short_cm / 2.0 + tol_cm)

    def to_dict(self) -> dict:
        return {
            "schema": "paper_calib_v1",
            "name": "A4",
            "size_cm": [round(self.long_cm, 2), round(self.short_cm, 2)],
            "origin": "center",
            "x_axis": "长边 P0→P1",
            "y_axis": "短边 P0→P3",
            "unit": "cm",
            "corners_px": [[round(u, 2), round(v, 2)] for u, v in self.corners_px],
            "corners_cm": [[round(x, 3), round(y, 3)] for x, y in self.corners_cm],
        }

    @classmethod
    def from_dict(cls, data: dict) -> "PaperCalibration":
        size = data.get("size_cm") or [PAPER_LONG_CM, PAPER_SHORT_CM]
        return cls(data["corners_px"], long_cm=size[0], short_cm=size[1])

    def save(self, path) -> Path:
        out = Path(path)
        out.parent.mkdir(parents=True, exist_ok=True)
        out.write_text(json.dumps(self.to_dict(), ensure_ascii=False, indent=2),
                       encoding="utf-8")
        return out

    @classmethod
    def load(cls, path) -> "PaperCalibration":
        data = json.loads(Path(path).read_text(encoding="utf-8"))
        return cls.from_dict(data)


def _r(x: float, nd: int = 1) -> float:
    return round(float(x), nd)


def paper_report(items, calib: PaperCalibration, *, target: str = "手机",
                 frame_size=None, ts: float | None = None) -> dict:
    """把一帧检测结果换算成纸面坐标并整理成 JSON（纯 Python，可单测）。

    ``items``：``[{"name", "conf", "box": [x1,y1,x2,y2]}, ...]``。
    每条检测使用检测框中心像素投影到纸面；手机取 ``target`` 类中置信度最高的一条。
    返回值中 ``phone.present=false`` 表示这一帧没看到目标；``in_paper=false`` 表示
    目标中心投到纸面后落在纸外（可能是目标不在纸上，或纸面标定/相机被挪动了）。
    """
    import time as _time
    half_l, half_s = calib.long_cm / 2.0, calib.short_cm / 2.0
    dets = []
    phone = None
    for it in items or []:
        box = it.get("box")
        if not box or len(box) != 4:
            continue
        x1, y1, x2, y2 = [float(v) for v in box]
        u, v = (x1 + x2) / 2.0, (y1 + y2) / 2.0
        x, y = calib.to_paper(u, v)
        foot = [calib.to_paper(uu, vv) for uu, vv in
                ((x1, y1), (x2, y1), (x2, y2), (x1, y2))]
        item = {
            "name": str(it.get("name", "")),
            "conf": _r(it.get("conf", 0.0), 3),
            "box": [int(round(x1)), int(round(y1)), int(round(x2)), int(round(y2))],
            "center_px": [_r(u), _r(v)],
            "frame": "paper", "unit": "cm",
            "x": _r(x), "y": _r(y),
            "distance_cm": _r(math.hypot(x, y)),
            "in_paper": bool(abs(x) <= half_l + 0.5 and abs(y) <= half_s + 0.5),
            "footprint_cm": [[_r(fx), _r(fy)] for fx, fy in foot],
        }
        dets.append(item)
        if item["name"] == target and (phone is None or item["conf"] > phone["conf"]):
            phone = item
    if phone is not None:
        phone_out = {
            "present": True, "name": phone["name"], "conf": phone["conf"],
            "box": phone["box"], "center_px": phone["center_px"],
            "x": phone["x"], "y": phone["y"],
            "distance_cm": phone["distance_cm"], "in_paper": phone["in_paper"],
        }
    else:
        phone_out = {"present": False, "name": target}
    fs = None
    if frame_size:
        fs = {"width": int(frame_size[0]), "height": int(frame_size[1])}
    return {
        "source": "vision/paper",
        "ts": _r(ts if ts is not None else _time.time(), 3),
        "frame": fs,
        "paper": calib.to_dict(),
        "detections": dets,
        "phone": phone_out,
        "note": "x 轴=长边 P0→P1，y 轴=短边 P0→P3，原点=纸中心，单位 cm；手机坐标取检测框中心投影",
    }
