"""A4 纸辅助 4×4 外参 T 标定（S02，按 docs/坐标系规范.md §5）。

思路：把 A4 纸（已知 29.7×21.0 cm 的平面刚体）平放在桌面上——

1. 彩色图里找 4 个纸角（``paper_detect.detect_a4`` 自动找，或手动给像素）；
2. 角点像素按视场角换算到深度图像素；
3. 在纸面内取深度点云拟合平面（最小二乘 + 离群剔除）；
4. 每个角的视线与平面求交 → 4 个相机系三维点（mm）；
5. 这 4 个点在桌面系里的坐标由纸的摆放决定：纸中心在桌面系的 (x, y) 偏移
   ``origin_xy`` + 纸长边绕 z 的偏航角 ``yaw_deg``；
6. ``Calib.from_points`` Umeyama 求 T（含 mm→cm 尺度），残差按规范 ≤10/≤15mm 校验。

约定
----
* 纸面系（右手系）：原点=纸中心，x=长边 P0→P1（指向相机侧），y 由右手定则
  ``y = z × x`` 决定（与短边 P0→P3 同线；实际方向自动取成让 z 朝上的那一端），
  z 向上；单位 cm；角点顺序与 ``paper.py`` / ``paper_detect.py`` 完全一致。
* 桌面系 D：原点=底座旋转轴∩桌面，x 前 / y 左 / z 上，cm（右手系）。
* ``calibrate_from_paper`` 会根据相机-纸面几何自动检查左右手：相机在桌面上方，
  纸面法向指向相机的一侧就是 +z；若角点顺序（P0→P1=P1-P0、P0→P3）算出的
  ``x×y`` 朝下，则把纸面 y 轴翻过来（``flip_y=True``），保证 z 向上。
* ``origin_xy`` 默认 (0, 0)、``yaw_deg`` 默认 0：这时桌面系暂时以**纸中心**为原点、
  纸长边为 x 轴（底座没装或懒得量偏移时先用）。量好纸中心相对底座轴的偏移和
  纸张朝向后再重跑本标定，就能换成完整的 D 系。
* 桌面平面在 T 输出（world）里 z = ``desk_height_cm``（``Calib.to_desk`` 会再减 h
  得到桌面 z=0），所以纸角点在 world 里的目标 z 都填 ``desk_height_cm``。
* 依赖 numpy（numpy 缺失时 import 本模块会失败；纯测试请放在 skipIf(np is None)）。
"""
from __future__ import annotations

import math
from typing import Any

import numpy as np

from .depth import (COLOR_HFOV_DEG, COLOR_VFOV_DEG, Calib, Intrinsics,
                    color_to_depth_point)

PAPER_LONG_CM = 29.7
PAPER_SHORT_CM = 21.0
# 纸面角点：(x, y) cm，顺序 P0→P1→P2→P3；与 paper.PAPER_CORNERS_CM 一致
PAPER_CORNERS_CM = (
    (-14.85, -10.5),
    (14.85, -10.5),
    (14.85, 10.5),
    (-14.85, 10.5),
)


# ---------------------------------------------------------------- 纸在桌面系里的摆放

def paper_corners_in_desk(origin_xy=(0.0, 0.0), yaw_deg: float = 0.0, *,
                          long_cm: float = PAPER_LONG_CM,
                          short_cm: float = PAPER_SHORT_CM,
                          desk_height_cm: float = 12.0,
                          flip_y: bool = False) -> list[tuple[float, float, float]]:
    """纸的 4 个角点在桌面系（world，z 含 h）里的坐标 (x, y, z_world)。

    ``origin_xy``：纸中心在桌面系里的 (x, y)（cm）；``yaw_deg``：纸长边相对桌面
    +x 绕 +z（向上）逆时针方向的角度（度）。``flip_y=True`` 时把纸面 y 轴反向
    （角点 1/3 互换语义），用于把「x×y 朝下」的角点顺序修正成 z 向上右手系。
    返回顺序与 ``PAPER_CORNERS_CM`` 一致。
    """
    ox, oy = float(origin_xy[0]), float(origin_xy[1])
    half_l, half_s = float(long_cm) / 2.0, float(short_cm) / 2.0
    local = [(-half_l, -half_s), (half_l, -half_s), (half_l, half_s), (-half_l, half_s)]
    if flip_y:
        local = [(px, -py) for px, py in local]
    th = math.radians(float(yaw_deg))
    c, s = math.cos(th), math.sin(th)
    out = []
    for px, py in local:
        x = ox + px * c - py * s
        y = oy + px * s + py * c
        out.append((round(x, 3), round(y, 3), float(desk_height_cm)))
    return out


# ---------------------------------------------------------------- 深度点云 → 纸面平面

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


def paper_corners_camera(corners_color_px, color_size, depth_frame, *,
                         hfov_deg: float = COLOR_HFOV_DEG,
                         vfov_deg: float = COLOR_VFOV_DEG,
                         color_intrinsics: dict | None = None,
                         max_mm: float = 8000.0, step: int = 2,
                         inner: float = 0.80,
                         min_points: int = 30):
    """彩色纸角像素 + 深度帧 → 4 个角点在相机系的三维坐标（mm）及平面信息。

    步骤：彩色角点 → 深度像素 → 在纸面内缩的多边形内取有效深度点 → 拟合平面 →
    各角点视线与平面求交。纸边缘深度容易混背景，所以平面只取内缩区域，
    角点位置靠平面求交补回来。返回 ``(corners_cam_mm, info)``。
    """
    if depth_frame is None:
        raise ValueError("没有深度帧")
    depth_mm = getattr(depth_frame, "depth_mm", None)
    intr: Intrinsics = getattr(depth_frame, "intr", None)
    if depth_mm is None or intr is None:
        raise ValueError("深度帧缺 depth_mm/intr")
    pts_color = [(float(p[0]), float(p[1])) for p in corners_color_px]
    if len(pts_color) != 4:
        raise ValueError("需要 4 个纸角点（彩色像素）")
    fw, fh = int(color_size[0]), int(color_size[1])
    pts_depth = [color_to_depth_point(u, v, fw, fh, intr,
                                      hfov_deg=hfov_deg, vfov_deg=vfov_deg,
                                      color_intrinsics=color_intrinsics)
                 for u, v in pts_color]
    h, w = depth_mm.shape[:2]
    cu = sum(p[0] for p in pts_depth) / 4.0
    cv = sum(p[1] for p in pts_depth) / 4.0
    inner_quad = [(cu + (u - cu) * inner, cv + (v - cv) * inner)
                  for u, v in pts_depth]
    us = np.arange(0, w, step, dtype=np.float64)
    vs = np.arange(0, h, step, dtype=np.float64)
    uu, vv = np.meshgrid(us, vs)
    inside = _in_convex_quad(uu, vv, inner_quad)
    ui = uu[inside].astype(int)
    vi = vv[inside].astype(int)
    if len(ui) == 0:
        raise ValueError("纸面区域不在深度图内")
    z = depth_mm[vi, ui].astype(np.float64)
    ok = (z > 0) & (z < float(max_mm))
    if int(ok.sum()) < int(min_points):
        raise ValueError(
            f"纸面有效深度点只有 {int(ok.sum())} 个（要求 ≥{min_points}）："
            "把相机拉远到 ≥0.6m、纸不要反光/过曝，或垫深色板")
    u_ok, v_ok, z_ok = uu[inside][ok], vv[inside][ok], z[ok]
    xc = (u_ok - intr.cx) * z_ok / intr.fx
    yc = (v_ok - intr.cy) * z_ok / intr.fy
    pts3 = np.stack([xc, yc, z_ok], axis=1)
    n, d, keep, rms = fit_plane(pts3)
    # 视线与平面求交：p = λ·dir，n·p + d = 0 → λ = -d / (n·dir)
    dirs = np.array([[(u - intr.cx) / intr.fx, (v - intr.cy) / intr.fy, 1.0]
                     for u, v in pts_depth], dtype=np.float64)
    denom = dirs @ n
    if np.any(np.abs(denom) < 1e-9):
        raise ValueError("角点视线与纸面平行（退化）")
    lam = -float(d) / denom
    if np.any(lam <= 0):
        raise ValueError("角点求交得到负深度：检查纸面平面拟合 / 深度单位")
    corners_cam = dirs * lam[:, None]
    info = {
        "corners_color_px": [[round(u, 1), round(v, 1)] for u, v in pts_color],
        "corners_depth_px": [[round(u, 1), round(v, 1)] for u, v in pts_depth],
        "plane_normal": [round(float(v), 6) for v in n],
        "plane_offset_mm": round(float(d), 3),
        "plane_rms_mm": round(float(rms), 3),
        "inlier_points": int(keep.sum()),
        "valid_points": int(ok.sum()),
    }
    return corners_cam, info


# ---------------------------------------------------------------- 彩色内参自标定

def _ray_plane_points(corners_px, fx: float, fy: float, cx: float, cy: float,
                      n, d):
    """彩色像素 → 视线与纸面平面求交（相机系 mm）。平面：n·p + d = 0。"""
    pts = []
    for u, v in corners_px:
        dirv = np.array([(u - cx) / fx, (v - cy) / fy, 1.0], dtype=np.float64)
        denom = float(n @ dirv)
        if abs(denom) < 1e-9:
            raise ValueError("角点视线与纸面平行（退化）")
        lam = -float(d) / denom
        if lam <= 0:
            raise ValueError("角点求交得到负深度：检查纸面/深度")
        pts.append(lam * dirv)
    return np.array(pts)


def _rect_residual(p, long_cm: float, short_cm: float,
                   pair_a_long: bool):
    """6 个残差：4 边 + 2 对角线（mm）。pair_a_long：0-1/2-3 为长边。"""
    L, S = float(long_cm) * 10.0, float(short_cm) * 10.0
    diag = math.hypot(L, S)
    e = [float(np.linalg.norm(p[i] - p[(i + 1) % 4])) for i in range(4)]
    target = [L, S, L, S] if pair_a_long else [S, L, S, L]
    return np.array([e[i] - target[i] for i in range(4)] + [
        float(np.linalg.norm(p[0] - p[2])) - diag,
        float(np.linalg.norm(p[1] - p[3])) - diag,
    ])


def _fit_color_params(px, n, d, hfov_deg, vfov_deg, color_w, color_h,
                      long_cm, short_cm, pair_a_long, iterations=30,
                      init=None):
    """优化彩色 (f, cx, cy)（方形像素）使 A4 四角恢复为 29.7×21.0 矩形。

    ``init`` 可传入上一轮结果 (f, cx, cy) 作热启动。返回 (fx=fy, cx, cy, rms_mm, corners_cam)。
    """
    fw, fh = float(color_w), float(color_h)
    fx0 = fw / (2.0 * math.tan(math.radians(hfov_deg) / 2.0))
    fy0 = fh / (2.0 * math.tan(math.radians(vfov_deg) / 2.0))
    f0 = math.sqrt(max(fx0, 1e-6) * max(fy0, 1e-6))
    fmin, fmax = max(60.0, 0.35 * f0), max(2400.0, 2.5 * f0)
    xmin, xmax = 0.15 * fw, 0.85 * fw
    ymin, ymax = 0.15 * fh, 0.85 * fh

    def eval_res(p):
        f = min(max(math.exp(p[0]), fmin), fmax)
        cx = min(max(p[1], xmin), xmax)
        cy = min(max(p[2], ymin), ymax)
        pts = _ray_plane_points(px, f, f, cx, cy, n, d)
        return _rect_residual(pts, long_cm, short_cm, pair_a_long), pts, (f, cx, cy)

    best = None
    starts = []
    if init:
        starts.append(tuple(float(v) for v in init))
    starts += [(f0, fw / 2.0, fh / 2.0), (f0 * 1.4, 0.58 * fw, fh / 2.0),
               (600.0, 0.58 * fw, 0.5 * fh), (520.0, 0.5 * fw, 0.5 * fh)]
    for f_s, cx_s, cy_s in starts:
        p = np.array([math.log(f_s), cx_s, cy_s], dtype=np.float64)
        r, pts, params = eval_res(p)
        cost = float(r @ r)
        lam_d = 1e-3
        for _ in range(int(iterations)):
            eps = 1e-4
            J = np.zeros((len(r), 3))
            for k in range(3):
                q = p.copy()
                q[k] += eps
                rq = eval_res(q)[0]
                J[:, k] = (rq - r) / eps
            A = J.T @ J + lam_d * np.eye(3)
            try:
                step = -np.linalg.solve(A, J.T @ r)
            except np.linalg.LinAlgError:
                break
            cand = p + step
            rc, pts_c, params_c = eval_res(cand)
            nc = float(rc @ rc)
            if nc < cost:
                p, r, pts, params, cost = cand, rc, pts_c, params_c, nc
                lam_d = max(1e-6, lam_d * 0.5)
            else:
                lam_d *= 4.0
                if lam_d > 1e6:
                    break
            if float(np.abs(step).sum()) < 1e-7:
                break
        if best is None or cost < best[0]:
            best = (cost, params, float(np.sqrt(cost / len(r))), pts)
    _, (f_b, cx_b, cy_b), rms, pts_b = best
    return f_b, cx_b, cy_b, rms, pts_b


def fit_color_intrinsics(corners_color_px, color_size, depth_frame, *,
                         hfov_deg: float = COLOR_HFOV_DEG,
                         vfov_deg: float = COLOR_VFOV_DEG,
                         long_cm: float = PAPER_LONG_CM,
                         short_cm: float = PAPER_SHORT_CM,
                         max_mm: float = 8000.0, inner: float = 0.80,
                         min_points: int = 30,
                         iterations: int = 30) -> dict:
    """A4 自标定彩色内参（fx=fy 方形像素 + 主点 cx/cy）。

    没有 D2C 时规格 FOV 与 UVC 实际画面常对不上（实测彩色主点偏右约 50px），
    只调 FOV 两参数拟合不出 A4 矩形。这里保持深度平面不动，用纸的已知长宽
    同时拟合 f、cx、cy，并自动判断哪组对边是长边（297mm），最后把四角整理成
    约定顺序 P0..P3：P0 最远、P2 最近、P0→P1 长边指向相机、P0→P3 短边指向相机。

    返回 ``{"fx","fy","cx","cy","hfov_deg","vfov_deg","rms_mm","corners_px",
    "corners_cam_mm","long_cm","short_cm"}``。
    """
    fw, fh = float(color_size[0]), float(color_size[1])
    px = [(float(p[0]), float(p[1])) for p in corners_color_px]
    cur = None                    # 当前彩色内参；初始用规格 FOV 中心近似
    best = None
    # 外循环：内参越准 → 彩色角点投到深度上的 ROI 越准 → 深度平面越准
    for it in range(3):
        _, info0 = paper_corners_camera(
            corners_color_px, color_size, depth_frame,
            hfov_deg=hfov_deg, vfov_deg=vfov_deg,
            color_intrinsics=cur, max_mm=max_mm,
            inner=inner, min_points=min_points)
        n = np.asarray(info0["plane_normal"], dtype=np.float64)
        d = float(info0["plane_offset_mm"])
        prev = (None if cur is None
                else (float(cur["fx"]), float(cur["cx"]), float(cur["cy"])))
        best = None
        for pair_a_long in (True, False):
            f_b, cx_b, cy_b, rms, pts = _fit_color_params(
                px, n, d, hfov_deg, vfov_deg, fw, fh, long_cm, short_cm,
                pair_a_long, iterations=iterations, init=prev)
            if best is None or rms < best["rms_mm"]:
                best = {"pair_a_long": pair_a_long, "fx": f_b, "fy": f_b,
                        "cx": cx_b, "cy": cy_b, "rms_mm": rms, "pts": pts}
        new = (best["fx"], best["cx"], best["cy"])
        if prev is not None and all(abs(a - b) < 0.05 for a, b in zip(new, prev)):
            cur = {"fx": new[0], "fy": new[0], "cx": new[1], "cy": new[2]}
            break
        cur = {"fx": new[0], "fy": new[0], "cx": new[1], "cy": new[2]}

    # 按约定整理角点顺序：P0 最远、P2 最近、P0→P1 长边、P0→P3 短边
    pts = best["pts"]
    dist = [float(np.linalg.norm(p)) for p in pts]
    k0 = int(np.argmax(dist))
    k2 = (k0 + 2) % 4
    long_edges = (0, 2) if best["pair_a_long"] else (1, 3)
    nxt, prv = (k0 + 1) % 4, (k0 - 1) % 4
    if k0 in long_edges:      # 边 k0→(k0+1) 是长边
        k1, k3 = nxt, prv
    else:
        k1, k3 = prv, nxt
    order_idx = [k0, k1, k2, k3]
    px_ordered = [px[i] for i in order_idx]
    cam_ordered = [pts[i] for i in order_idx]
    f_b, cx_b, cy_b = best["fx"], best["cx"], best["cy"]
    hf = math.degrees(2.0 * math.atan(fw / (2.0 * f_b)))
    vf = math.degrees(2.0 * math.atan(fh / (2.0 * f_b)))
    return {
        "fx": round(float(f_b), 3),
        "fy": round(float(f_b), 3),
        "cx": round(float(cx_b), 2),
        "cy": round(float(cy_b), 2),
        "hfov_deg": round(float(hf), 2),
        "vfov_deg": round(float(vf), 2),
        "rms_mm": round(float(best["rms_mm"]), 2),
        "corners_px": [[round(float(u), 1), round(float(v), 1)]
                       for u, v in px_ordered],
        "corners_cam_mm": [[round(float(v), 2) for v in row]
                           for row in cam_ordered],
        "long_cm": float(long_cm),
        "short_cm": float(short_cm),
    }


# ---------------------------------------------------------------- 组装 T

def calibrate_from_paper(corners_color_px, color_size, depth_frame, *,
                         origin_xy=(0.0, 0.0), yaw_deg: float = 0.0,
                         desk_height_cm: float = 12.0,
                         long_cm: float = PAPER_LONG_CM,
                         short_cm: float = PAPER_SHORT_CM,
                         hfov_deg: float = COLOR_HFOV_DEG,
                         vfov_deg: float = COLOR_VFOV_DEG,
                         max_mm: float = 8000.0,
                         fit_fov: bool = False,
                         color_intrinsics: dict | None = None) -> tuple[Calib, dict]:
    """A4 纸角点 + 深度帧 + 纸摆放 → ``(Calib, info)``。

    残差超标由 ``Calib.from_points`` 抛 ValueError；成功时 ``info`` 含四点对应与
    平面拟合统计，可直接写进 ``latest_T.json`` 方便复查。
    ``fit_fov=True`` 时先用纸的已知长宽自标定彩色内参（无 D2C 时规格 FOV/主点
    常与 UVC 实际画面对不上），同时把纸角整理成约定顺序，再求 T；
    ``info["color_intrinsics"]`` / ``info["color_fov_deg"]`` 记录之。
    """
    fit_info = None
    if fit_fov:
        fit_info = fit_color_intrinsics(
            corners_color_px, color_size, depth_frame,
            hfov_deg=hfov_deg, vfov_deg=vfov_deg,
            long_cm=long_cm, short_cm=short_cm,
            max_mm=max_mm, inner=0.80, min_points=30)
        corners_color_px = [(float(u), float(v)) for u, v in fit_info["corners_px"]]
        color_intrinsics = {"fx": fit_info["fx"], "fy": fit_info["fy"],
                            "cx": fit_info["cx"], "cy": fit_info["cy"]}
    corners_cam, info = paper_corners_camera(
        corners_color_px, color_size, depth_frame,
        hfov_deg=hfov_deg, vfov_deg=vfov_deg,
        color_intrinsics=color_intrinsics, max_mm=max_mm)
    # 右手系 + z 向上：相机在桌面上方，纸面法向指向相机（原点）的一侧就是 +z。
    # 角点顺序 P0→P1(长边)、P0→P3(短边) 的 x×y 若朝下，则把纸面 y 轴翻过来。
    cc = np.asarray(corners_cam, dtype=np.float64)
    n_up = np.asarray(info["plane_normal"], dtype=np.float64)
    if float(n_up @ (-cc.mean(axis=0))) < 0:
        n_up = -n_up
    cross_xy = np.cross(cc[1] - cc[0], cc[3] - cc[0])
    flip_y = bool(float(cross_xy @ n_up) < 0)
    desk_pts = paper_corners_in_desk(
        origin_xy=origin_xy, yaw_deg=yaw_deg,
        long_cm=long_cm, short_cm=short_cm, desk_height_cm=desk_height_cm,
        flip_y=flip_y)
    calib = Calib.from_points(corners_cam, desk_pts, desk_height_cm=desk_height_cm)
    if fit_info is not None:
        info["color_intrinsics"] = {
            "fx": fit_info["fx"], "fy": fit_info["fy"],
            "cx": fit_info["cx"], "cy": fit_info["cy"]}
        info["color_fov_deg"] = [fit_info["hfov_deg"], fit_info["vfov_deg"]]
        info["color_fit_rms_mm"] = fit_info["rms_mm"]
        info["corners_color_px"] = fit_info["corners_px"]
    info.update({
        "paper_axis_flipped": flip_y,      # True = 纸面 +y 取了短边 P0→P3 的反方向（保证 z 向上）
        "paper_origin_cm": [float(origin_xy[0]), float(origin_xy[1])],
        "paper_yaw_deg": float(yaw_deg),
        "paper_size_cm": [float(long_cm), float(short_cm)],
        "corners_cam_mm": [[round(float(v), 2) for v in row] for row in corners_cam],
        "corners_desk_cm": [[round(float(v), 3) for v in row] for row in desk_pts],
    })
    return calib, info


__all__ = ["PAPER_CORNERS_CM", "paper_corners_in_desk", "fit_plane",
           "paper_corners_camera", "fit_color_intrinsics",
           "calibrate_from_paper"]
