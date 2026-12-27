"""手机标定使用的深度平面拟合与四边形采样。"""
import numpy as np


def fit_plane(points, *, tol_mm: float = 15.0, max_iter: int = 3):
    """最小二乘 + 离群剔除拟合平面，返回 ``(n, d, keep_mask, rms_mm)``。

    平面：``n·p + d = 0``，n 单位法向。点太少或退化抛 ValueError。
    """
    pts = np.asarray(points, dtype=np.float64).reshape(-1, 3)
    if len(pts) < 3:
        raise ValueError("拟合平面至少需要 3 个点")
    keep = np.ones(len(pts), dtype=bool)
    n = np.array([0.0, 0.0, 1.0])
    d = 0.0
    for _ in range(max_iter):
        p = pts[keep]
        if len(p) < 3:
            raise ValueError("纸面有效点太少，无法拟合平面")
        c = p.mean(axis=0)
        _, _, vt = np.linalg.svd(p - c, full_matrices=False)
        n = vt[-1]
        d = -float(n @ c)
        err = np.abs(pts @ n + d)
        med = float(np.median(err[keep]))
        new_keep = err <= max(float(tol_mm), 3.0 * med)
        if new_keep.sum() < 3 or np.array_equal(new_keep, keep):
            break
        keep = new_keep
    err_keep = np.abs(pts[keep] @ n + d)
    rms = float(np.sqrt(np.mean(err_keep ** 2)))
    return n, d, keep, rms


def _in_convex_quad(uu, vv, quad):
    """向量化判断像素点是否在凸四边形内（quad 按绕圈顺序）。"""
    poly = [(float(u), float(v)) for u, v in quad]
    area = 0.0
    for i in range(4):
        u1, v1 = poly[i]
        u2, v2 = poly[(i + 1) % 4]
        area += u1 * v2 - u2 * v1
    sign = 1.0 if area >= 0 else -1.0
    inside = np.ones(uu.shape, dtype=bool)
    for i in range(4):
        u1, v1 = poly[i]
        u2, v2 = poly[(i + 1) % 4]
        cross = (u2 - u1) * (vv - v1) - (v2 - v1) * (uu - u1)
        inside &= (sign * cross) >= 0
    return inside
