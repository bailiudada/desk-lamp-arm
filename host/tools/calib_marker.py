"""4×4 外参 T 标定工具（手机屏幕 ArUco 标记辅助，S02 / 规范 §5）。

用法::

    cd host
    python -X utf8 tools/calib_marker.py --marker-cm 6.0
    python -X utf8 tools/calib_marker.py --marker-cm 6.0 --phone-height-cm 0.8

手机全屏显示 `host/tools/calib_marker_4x4_50_id0.png`（DICT_4X4_50, id=0），
把手机平放在桌面上、屏幕朝上，测量屏幕上**黑色方块（含黑边）的外边长 cm**，
填到 `--marker-cm`。预览窗口：看到绿框后空格/C/回车标定，Q/ESC 退出；
结果窗口会一直停留，按 Q/ESC 或关闭窗口才退出。

做法
----
* 标记四角由 ArUco 在彩色图中定位；手机屏幕是镜面，结构光深度在上面常无效，
  所以不用屏幕上的深度点：在标记周围一圈桌面上拟合深度平面（桌面），
  再沿法向往相机方向平移 `phone-height-cm`（手机厚度，默认 0.8cm）得到
  屏幕平面；彩色标记角点的视线与该平面求交得到相机系 3D 点。
* 彩色内参优先读已有 `calib/latest_T.json` 的 `color_intrinsics`（相机不动时一直有效），
  没有则退回规格 FOV/画面中心。
* 使用 ArUco 解码后的原图角点顺序。原图上方为 +X，左方为 +Y，+Z 离开屏幕向上。
  标记中心偏移和偏航把上述标记坐标变换到灯座桌面系。
* 产出写入 `host/calib/latest_T.json`（同 A4 格式，另含 marker 字段）。
"""
from __future__ import annotations

import argparse
import json
import math
import sys
import time
from datetime import datetime
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))


AXIS_CONVENTION = "ArUco 原图上方 +X、左方 +Y、屏幕向上 +Z；按标记中心偏移与偏航对齐灯座桌面系"


def _write_png(cv2, path, image) -> bool:
    ok, buf = cv2.imencode(".png", image)
    if not ok:
        return False
    buf.tofile(str(path))
    return True


def _load_color_intrinsics(path, dcfg, width, height, override=None):
    """优先读已有 latest_T.json 的彩色内参，否则 None（调用方退回 FOV）。"""
    if override:
        fx, fy, cx, cy = override
        return {"fx": float(fx), "fy": float(fy), "cx": float(cx), "cy": float(cy)}
    try:
        data = json.loads(Path(path).read_text(encoding="utf-8"))
        ci = data.get("color_intrinsics")
        if ci and float(ci.get("fx", 0)) > 0:
            return {"fx": float(ci["fx"]), "fy": float(ci["fy"]),
                    "cx": float(ci["cx"]), "cy": float(ci["cy"])}
    except Exception:
        pass
    return None


def _detect_marker(cv2, gray, detector, marker_id):
    corners, ids, _ = detector.detectMarkers(gray)
    if ids is None:
        return None
    for c, i in zip(corners, ids.reshape(-1)):
        if marker_id is None or int(i) == int(marker_id):
            return c.reshape(4, 2).astype(float), int(i)
    return None


def _marker_plane_guesses(cv2, np, corners, local_cm, fx, fy, cx, cy):
    """用标记实测尺寸估计候选平面，仅供筛选深度点云。"""
    model_mm = np.array([(10 * x, 10 * y, 0.0) for x, y in local_cm])
    camera = np.array([[fx, 0.0, cx], [0.0, fy, cy], [0.0, 0.0, 1.0]])
    for method in (cv2.SOLVEPNP_IPPE, cv2.SOLVEPNP_ITERATIVE):
        _, rotations, translations, errors = cv2.solvePnPGeneric(
            model_mm, corners, camera, None, flags=method,
        )
        candidates = []
        for rvec, tvec, error in zip(rotations, translations, errors):
            if not np.isfinite(error).all() or float(error.item()) > 3.0:
                continue
            rotation, _ = cv2.Rodrigues(rvec)
            camera_points = model_mm @ rotation.T + tvec.ravel()
            normal = rotation[:, 2]
            offset = -float(normal @ tvec.ravel())
            if offset > 0 and np.all(camera_points[:, 2] > 0):
                candidates.append((normal, offset))
        if candidates:
            return candidates
    return []


def _depth_planes(depth_frame, quad_depth_px, np, fit_plane, in_quad,
                  *, flat_marker=False, guesses=(), diagnostics=None, step=2, min_points=40, max_mm=6000.0):
    depth = depth_frame.depth_mm
    intr = depth_frame.intr
    h, w = depth.shape[:2]
    cx = sum(p[0] for p in quad_depth_px) / 4.0
    cy = sum(p[1] for p in quad_depth_px) / 4.0
    regions = ((0.8, 0.0), (1.3, 1.05)) if flat_marker else (
        (1.9, 1.10), (2.4, 1.05), (1.0, 0.0))
    us = np.arange(0, w, step, dtype=np.float64)
    vs = np.arange(0, h, step, dtype=np.float64)
    uu, vv = np.meshgrid(us, vs)
    for outer, inner in regions:
        q_out = [(cx + (u - cx) * outer, cy + (v - cy) * outer) for u, v in quad_depth_px]
        q_in = ([(cx + (u - cx) * inner, cy + (v - cy) * inner) for u, v in quad_depth_px]
                if inner > 0 else None)
        sel = in_quad(uu, vv, q_out)
        if q_in is not None:
            sel &= ~in_quad(uu, vv, q_in)
        region = "黑框内" if flat_marker and not inner else f"周围×{outer:g}"
        sampled = int(sel.sum())
        if sampled < min_points:
            if diagnostics is not None:
                diagnostics.append(f"{region}仅覆盖 {sampled} 个采样像素")
            continue
        ui = uu[sel].astype(int)
        vi = vv[sel].astype(int)
        z = depth[vi, ui].astype(np.float64)
        ok = (z > 0) & (z < float(max_mm))
        valid = int(ok.sum())
        if valid < min_points:
            if diagnostics is not None:
                diagnostics.append(f"{region}有效深度 {valid}/{sampled} 点（至少 {min_points}）")
            continue
        u_ok, v_ok, z_ok = uu[sel][ok], vv[sel][ok], z[ok]
        xc = (u_ok - intr.cx) * z_ok / intr.fx
        yc = (v_ok - intr.cy) * z_ok / intr.fy
        pts3 = np.stack([xc, yc, z_ok], axis=1)
        for index, guess in enumerate(guesses or (None,), 1):
            points = pts3
            detail = f"{region}候选{index} 有效深度 {valid}/{sampled} 点"
            if guess is not None:
                normal, offset = guess
                # 彩色和深度尚未做 D2C，留出 50 mm 法向间距供深度复核。
                distances = np.abs(pts3 @ normal + offset)
                points = pts3[distances <= 50.0]
                detail += f"，距彩色平面≤50mm {len(points)} 点，距离中位 {np.median(distances):.0f}mm"
                if len(points) < min_points:
                    if diagnostics is not None:
                        diagnostics.append(detail)
                    continue
            try:
                n, d, keep, rms = fit_plane(points, tol_mm=15.0, max_iter=3)
            except ValueError:
                if diagnostics is not None:
                    diagnostics.append(detail + "，深度点无法拟合平面")
                continue
            if d < 0:
                n, d = -n, -d
            angle = math.degrees(math.acos(float(np.clip(n @ normal, -1, 1)))) if guess is not None else 0
            count = int(keep.sum())
            if diagnostics is not None:
                diagnostics.append(detail + f"，法向差 {angle:.1f}°，RMS {rms:.1f}mm，内点 {count}/{len(points)}")
            if angle <= 15.0 and rms <= 15.0 and count >= max(min_points, math.ceil(0.6 * len(points))):
                yield n, d, rms, count, outer


def main() -> int:
    ap = argparse.ArgumentParser(description="手机屏幕 ArUco 标记标定外参 T")
    ap.add_argument("--cfg", default=None)
    ap.add_argument("--camera", default="astra")
    ap.add_argument("--width", type=int, default=640)
    ap.add_argument("--height", type=int, default=480)
    ap.add_argument("--fps", type=float, default=30.0)
    ap.add_argument("--dll-dir", default=None)
    ap.add_argument("--marker-id", type=int, default=0)
    ap.add_argument("--marker-cm", type=float, required=True,
                    help="标记黑框沿原图 +X 方向的实测外边长，cm")
    ap.add_argument("--marker-y-cm", type=float, default=None,
                    help="标记黑框沿原图 +Y 方向的实测外边长，cm。默认与 X 相同")
    ap.add_argument("--phone-height-cm", type=float, default=0.8,
                    help="手机屏幕离桌面的高度（手机厚度），cm，默认 0.8")
    ap.add_argument("--color-intrinsics", default=None,
                    help="fx,fy,cx,cy（默认读 calib/latest_T.json 里的）")
    ap.add_argument("--origin", nargs=2, type=float, default=None, metavar=("X", "Y"),
                    help="标记中心在灯座桌面系里的 (x, y) cm（默认读 settings.calibration.paper_offset_cm）")
    ap.add_argument("--yaw", type=float, default=None, help="标记 x 轴相对桌面 +x 逆时针角度，度")
    ap.add_argument("--desk-height", type=float, default=None)
    ap.add_argument("--out", default=None)
    ap.add_argument("--save-frame", default=None)
    ap.add_argument("--auto-continue", action="store_true",
                    help="成功后自动关闭标定窗口并返回启动器")
    ap.add_argument("--no-window", action="store_true")
    ap.add_argument("--debug", action="store_true")
    args = ap.parse_args()
    marker_x = args.marker_cm
    marker_y = args.marker_y_cm if args.marker_y_cm is not None else marker_x
    if not (math.isfinite(marker_x) and math.isfinite(marker_y) and marker_x > 0 and marker_y > 0):
        ap.error("标记 X/Y 边长必须是正的有限值")
    if not math.isfinite(args.phone_height_cm) or args.phone_height_cm < 0:
        ap.error("标记离桌高度必须是非负的有限值")

    import numpy as np
    import cv2
    from lamp_host.config import settings
    from lamp_host.video.source import UvcSource
    from lamp_host.vision.depth import OpenNIDepthSource, Calib, color_to_depth_point
    from lamp_host.vision.calibrate import fit_plane, _in_convex_quad
    from lamp_host.vision.statefile import write_state

    cfg = settings.load(args.cfg)
    cb = settings.get(cfg, "calibration", {}) or {}
    origin = list(args.origin) if args.origin is not None else list(cb.get("paper_offset_cm", [0.0, 0.0]) or [0.0, 0.0])
    yaw = float(args.yaw) if args.yaw is not None else float(cb.get("paper_yaw_deg", 0.0) or 0.0)
    world = settings.get(cfg, "world", {}) or {}
    desk_h = float(args.desk_height) if args.desk_height is not None else float(world.get("desk_height_cm", 12.0))
    v = settings.get(cfg, "vision", {}) or {}
    dcfg = v.get("depth", {}) or {}
    dll_dir = args.dll_dir or dcfg.get("openni2_dir")
    hfov = float(dcfg.get("color_hfov_deg", 80.9))
    vfov = float(dcfg.get("color_vfov_deg", 51.7))
    out_path = Path(args.out) if args.out else ROOT / "calib" / "latest_T.json"
    frame_path = Path(args.save_frame) if args.save_frame else ROOT / "runs" / "calib_marker_frame.png"
    frame_path.parent.mkdir(parents=True, exist_ok=True)
    ci_override = None
    if args.color_intrinsics:
        vals = [float(x) for x in args.color_intrinsics.split(",")]
        if len(vals) != 4:
            print("--color-intrinsics 需要 fx,fy,cx,cy 四个数")
            return 2
        ci_override = vals
    # 总入口输出到本轮独立目录，仅沿用相机内参，不读取旧桌面变换 T。
    source = ROOT / (dcfg.get("calib") or "calib/latest_T.json") if args.auto_continue else out_path
    color_intr = _load_color_intrinsics(source, dcfg, args.width, args.height, ci_override)
    configured_intr = cb.get("color_intrinsics")
    intr_source = "启动参数" if ci_override else "已有标定"
    if color_intr is None and configured_intr is not None:
        try:
            fx, fy, cx, cy = map(float, configured_intr)
            if not (all(map(math.isfinite, (fx, fy, cx, cy))) and fx > 0 and fy > 0):
                raise ValueError
        except (TypeError, ValueError):
            ap.error("calibration.color_intrinsics 需要有效的 fx, fy, cx, cy")
        color_intr = dict(fx=fx, fy=fy, cx=cx, cy=cy)
        intr_source = "当前配置"
    if color_intr:
        print(f"[marker] 彩色内参：fx={color_intr['fx']:.2f} fy={color_intr['fy']:.2f} "
              f"cx={color_intr['cx']:.2f} cy={color_intr['cy']:.2f}（来自{intr_source}）")
    else:
        print("[marker] 还没有彩色内参，用规格 FOV/画面中心近似（精度一般；建议先标定过一次）")

    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    det = cv2.aruco.ArucoDetector(dictionary, cv2.aruco.DetectorParameters())
    ds = OpenNIDepthSource(dll_dir=dll_dir)
    try:
        ds.open()
    except Exception as exc:
        print(f"[marker] 打不开 OpenNI2 深度相机：{exc}")
        return 1
    src = UvcSource(args.camera, width=args.width, height=args.height, fps=args.fps)

    def fit_T_fixed_scale(cam, desk_pts, desk_h):
        """固定 mm→cm 比例 0.1 的刚体拟合（不放开尺度）。

        深度相机 mm 是真实尺度，T 的线性部分只能是 0.1×旋转；若像 A4 的
        Umeyama 那样放开尺度，彩色内参有偏差时会把它吸到 0.113 之类，
        桌面整体 z 就漂了 5cm。这里固定 0.1，残差超标按规范报错。
        """
        cam = np.asarray(cam, dtype=np.float64).reshape(-1, 3)
        pd = np.asarray(desk_pts, dtype=np.float64).reshape(-1, 3)
        cc, cd = cam.mean(axis=0), pd.mean(axis=0)
        p0, d0 = cam - cc, pd - cd
        cov = p0.T @ d0 / len(cam)
        u, s, vt = np.linalg.svd(cov)
        sg = 1.0 if np.linalg.det(vt.T @ u.T) > 0 else -1.0
        rot = vt.T @ np.diag([1.0, 1.0, sg]) @ u.T
        m = 0.1 * rot
        t = cd - m @ cc
        matrix = np.vstack([np.hstack([m, t[:, None]]), [0.0, 0.0, 0.0, 1.0]])
        calib = Calib(matrix, desk_height_cm=desk_h)
        err_mm = np.linalg.norm((m @ cam.T).T + t - pd, axis=1) * 10.0
        calib.residual_mm = {"mean": round(float(err_mm.mean()), 2),
                             "max": round(float(err_mm.max()), 2), "n": len(cam)}
        if calib.residual_mm["mean"] > 10 or calib.residual_mm["max"] > 15:
            raise ValueError(
                f"标定残差超标：平均 {calib.residual_mm['mean']}mm、"
                f"最大 {calib.residual_mm['max']}mm（规范要求 ≤10 / ≤15）")
        return calib

    def build_T(image, corners_px, depth_frame):
        h, w = image.shape[:2]
        corners_px = np.asarray(corners_px, dtype=np.float64).reshape(4, 2)
        # 标记角点 → 深度像素 → 周围桌面平面
        fd = getattr(depth_frame, "depth_mm", None)
        intr = getattr(depth_frame, "intr", None)
        if fd is None or intr is None:
            raise ValueError("没有深度帧")
        qd = [color_to_depth_point(u, v, w, h, intr, hfov_deg=hfov, vfov_deg=vfov,
                                   color_intrinsics=color_intr) for u, v in corners_px]
        # 彩色角点 → 归一化视线（用彩色内参直接当深度相机系视线；和 A4 标定一致）
        if color_intr:
            fx, fy, cx, cy = color_intr["fx"], color_intr["fy"], color_intr["cx"], color_intr["cy"]
        else:
            fx = w / (2.0 * math.tan(math.radians(hfov) / 2.0))
            fy = h / (2.0 * math.tan(math.radians(vfov) / 2.0))
            cx, cy = w / 2.0, h / 2.0
        dirs = np.array([[(u - cx) / fx, (v - cy) / fy, 1.0] for u, v in corners_px])
        # ArUco 按图案解码恢复原图的左上、右上、右下、左下。
        hx, hy = marker_x / 2.0, marker_y / 2.0
        local = [(hx, hy), (hx, -hy), (-hx, -hy), (-hx, hy)]
        th = math.radians(yaw)
        cth, sth = math.cos(th), math.sin(th)
        desk_pts = []
        for lx, ly in local:
            desk_pts.append((round(origin[0] + lx * cth - ly * sth, 3),
                             round(origin[1] + lx * sth + ly * cth, 3),
                             round(desk_h + float(args.phone_height_cm), 3)))
        flat_marker = args.phone_height_cm == 0
        guesses = ()
        if flat_marker and color_intr:
            guesses = _marker_plane_guesses(cv2, np, corners_px, local, fx, fy, cx, cy)
            if not guesses:
                raise ValueError("彩色四角无法求得可信的标记平面，请让完整黑框入镜并避免过于侧视")
        error = "标记区域找不到稳定的桌面深度平面"
        if guesses:
            error = "纸面附近的深度点不足或平面与彩色四角不一致"
        diagnostics = []
        for n, d, rms, npts, outer in _depth_planes(
            depth_frame, qd, np, fit_plane, _in_convex_quad,
            flat_marker=flat_marker, guesses=guesses, diagnostics=diagnostics,
        ):
            denom = dirs @ n
            d_marker = d - args.phone_height_cm * 10.0
            if d_marker <= 0 or np.any(denom >= -1e-9):
                error = "标记四角的视线未在相机前方与拟合平面相交"
                continue
            cam = dirs * (-d_marker / denom)[:, None]
            normal = np.cross(cam[3] - cam[0], cam[1] - cam[0])
            if float(normal @ n) <= 0:
                error = "标记法向与桌面向上方向不一致，请检查标记是否镜像或倒扣"
                continue
            try:
                calib = fit_T_fixed_scale(cam, desk_pts, desk_h)
            except ValueError as exc:
                x_lengths = np.linalg.norm(cam[[3, 2]] - cam[[0, 1]], axis=1) / 10.0
                y_lengths = np.linalg.norm(cam[[1, 2]] - cam[[0, 3]], axis=1) / 10.0
                error = (f"{exc}。反投影边长 X={x_lengths[0]:.1f}/{x_lengths[1]:.1f}cm，"
                         f"Y={y_lengths[0]:.1f}/{y_lengths[1]:.1f}cm，"
                         f"平面 RMS={rms:.1f}mm、内点={npts}")
                continue
            info = {
                "plane_rms_mm": round(float(rms), 3), "plane_points": int(npts),
                "ring_scale": outer,
                "corners_px": np.round(corners_px, 2).tolist(),
                "corners_cam_mm": np.round(cam, 2).tolist(),
                "corners_desk_cm": desk_pts,
            }
            return calib, info, corners_px
        if diagnostics:
            error += "。深度诊断：" + "；".join(diagnostics)
        raise ValueError(error)

    def overlay(image, px, label, ok=True, extra=""):
        vis = image.copy()
        if px is not None:
            pts = np.asarray(px, dtype=np.int32).reshape(-1, 1, 2)
            cv2.polylines(vis, [pts], True, (0, 255, 0) if ok else (0, 165, 255), 2)
            for i, (u, vv) in enumerate(px):
                cv2.circle(vis, (int(round(u)), int(round(vv))), 4, (0, 0, 255), -1)
                cv2.putText(vis, f"P{i}", (int(u) + 5, int(vv) - 5),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 255), 1, cv2.LINE_AA)
            center = tuple(np.rint(px.mean(axis=0)).astype(int))
            for axis, edge, color in (("+X", (0, 1), (0, 215, 255)),
                                      ("+Y", (0, 3), (255, 255, 0))):
                tip = tuple(np.rint(px[list(edge)].mean(axis=0)).astype(int))
                cv2.arrowedLine(vis, center, tip, color, 2, cv2.LINE_AA, tipLength=0.25)
                cv2.putText(vis, axis, (tip[0] + 4, tip[1] - 4),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.55, color, 2, cv2.LINE_AA)
        cv2.putText(vis, label, (8, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.6,
                    (0, 255, 0) if ok else (0, 165, 255), 2, cv2.LINE_AA)
        if extra:
            cv2.putText(vis, extra, (8, 46), cv2.FONT_HERSHEY_SIMPLEX, 0.55,
                        (0, 255, 0), 1, cv2.LINE_AA)
        return vis

    def save_failed_pair(image, corners, depth_frame):
        if depth_frame is None:
            return
        try:
            h, w = image.shape[:2]
            depth = depth_frame.depth_mm
            intr = depth_frame.intr
            quad = np.asarray([
                color_to_depth_point(u, v, w, h, intr, hfov_deg=hfov, vfov_deg=vfov,
                                     color_intrinsics=color_intr) for u, v in corners
            ])
            preview = cv2.applyColorMap(np.clip(depth / 3000 * 255, 0, 255).astype(np.uint8),
                                        cv2.COLORMAP_TURBO)
            preview[depth == 0] = 0
            center = quad.mean(axis=0)
            for scale in (0.8, 1.05, 1.3):
                region = center + (quad - center) * scale
                cv2.polylines(preview, [np.rint(region).astype(np.int32)], True, (255, 255, 255), 1)
            color = overlay(image, corners, "Color: detected marker", False)
            cv2.putText(preview, "Depth: sampled regions", (8, 22), cv2.FONT_HERSHEY_SIMPLEX,
                        0.6, (255, 255, 255), 2, cv2.LINE_AA)
            stem = frame_path.with_name("calib_marker_failure")
            _write_png(cv2, stem.with_suffix(".png"), np.hstack([color, cv2.resize(preview, (w, h))]))
            np.savez_compressed(stem.with_suffix(".npz"), color=image, depth_mm=depth,
                                corners_px=corners, depth_quad_px=quad,
                                depth_intrinsics=[intr.fx, intr.fy, intr.cx, intr.cy])
            print(f"[marker] 已保存本次失败的彩色与深度对照：{stem.with_suffix('.png')}")
        except (OSError, ValueError, cv2.error) as exc:
            print(f"[marker] 无法保存失败诊断：{exc}")

    try:
        src.open()
        if args.no_window:
            fr = src.read(timeout=25.0)
            if fr is None:
                print("[marker] 取不到彩色画面")
                return 1
            _, df = ds.read()
            gray = cv2.cvtColor(fr.image, cv2.COLOR_BGR2GRAY)
            found = _detect_marker(cv2, gray, det, args.marker_id)
            if found is None:
                print(f"[marker] 没找到 ArUco 标记（id={args.marker_id}），把手机屏幕调亮、整张标记入镜")
                return 2
            corners_px, mid = found
            try:
                calib, info, px = build_T(fr.image, corners_px, df)
            except ValueError:
                save_failed_pair(fr.image, corners_px, df)
                raise
            _ = _write_png(cv2, frame_path, overlay(fr.image, px, f"marker id={mid} OK", True))
            payload = {
                "frame": "desk", "unit_in": "mm", "unit_out": "cm",
                "desk_height_cm": desk_h, "T": calib.matrix.tolist(),
                "rms_mm": calib.residual_mm["mean"], "max_mm": calib.residual_mm["max"],
                "residual_mm": calib.residual_mm,
                "points": [
                    {"px": info["corners_px"][i], "camera_mm": info["corners_cam_mm"][i],
                     "desk_cm": info["corners_desk_cm"][i]} for i in range(4)],
                "created": datetime.now().isoformat(timespec="seconds"),
                "camera": f"UVC {args.camera!r} + OpenNI2 depth (ArUco marker, no D2C)",
                "origin": {"paper_offset_cm": [float(origin[0]), float(origin[1])], "paper_yaw_deg": yaw},
                "color_intrinsics": color_intr,
                "marker": {"dictionary": "DICT_4X4_50", "id": int(mid),
                           "side_cm": marker_x, "size_xy_cm": [marker_x, marker_y],
                           "phone_height_cm": float(args.phone_height_cm),
                           "plane_rms_mm": info["plane_rms_mm"], "plane_points": info["plane_points"]},
                "axis_convention": AXIS_CONVENTION,
            }
            write_state(out_path, payload, indent=2)
            print(f"[marker] 标定成功：残差均值 {calib.residual_mm['mean']}mm、最大 {calib.residual_mm['max']}mm")
            for i in range(4):
                print(f"  P{i}: 像素 {info['corners_px'][i]} → 相机 {info['corners_cam_mm'][i]} mm → 桌面 {info['corners_desk_cm'][i]} cm")
            print(f"[marker] 已写入 {out_path}；复查图 {frame_path}")
            print(f"[marker] 下一步：cd host && python -X utf8 -m lamp_host.vision.demo --depth --state runs/desk_state.json")
            return 0
        print("[marker] 预览窗口已打开：将标记平放在桌面上；出现绿框后按 空格/C 标定，Q/ESC 退出")
        win, rwin = "calib_marker", "calib_marker_result"
        last = None
        deadline = time.monotonic() + 30
        while True:
            fr = src.read(timeout=0.5)
            if fr is None:
                if time.monotonic() >= deadline:
                    print("[marker] 30 秒未收到相机画面，请检查相机连接和占用。")
                    return 1
                if cv2.waitKey(1) & 0xFF in (27, ord("q"), ord("Q")):
                    break
                continue
            deadline = time.monotonic() + 30
            gray = cv2.cvtColor(fr.image, cv2.COLOR_BGR2GRAY)
            found = _detect_marker(cv2, gray, det, args.marker_id)
            if found is None:
                vis = overlay(fr.image, None, "no marker: put phone screen up, full marker, well lit", False)
                last = None
            else:
                corners_px, mid = found
                last = (fr.image.copy(), corners_px, mid)
                vis = overlay(fr.image, corners_px, "marker found: SPACE/C=calibrate  Q=quit",
                              True, f"X={marker_x:g}cm  Y={marker_y:g}cm  height={args.phone_height_cm:g}cm")
            cv2.imshow(win, vis)
            key = cv2.waitKey(1) & 0xFF
            try:
                visible = cv2.getWindowProperty(win, cv2.WND_PROP_VISIBLE)
            except cv2.error:
                visible = 1
            if key in (27, ord("q"), ord("Q")) or visible < 1:
                break
            if key in (32, ord("c"), ord("C"), 13):
                if last is None:
                    print("[marker] 当前帧没看到标记，摆好后重新按空格")
                    continue
                image0, corners_px, mid = last
                df = None
                try:
                    _, df = ds.read()
                    if df is None:
                        raise ValueError("深度帧没取到")
                    calib, info, px = build_T(image0, corners_px, df)
                except Exception as exc:
                    print(f"[marker] 标定失败：{exc}")
                    save_failed_pair(image0, corners_px, df)
                    continue
                _ = _write_png(cv2, frame_path, overlay(image0, px, f"marker id={mid} OK", True))
                payload = {
                    "frame": "desk", "unit_in": "mm", "unit_out": "cm",
                    "desk_height_cm": desk_h, "T": calib.matrix.tolist(),
                    "rms_mm": calib.residual_mm["mean"], "max_mm": calib.residual_mm["max"],
                    "residual_mm": calib.residual_mm,
                    "points": [
                        {"px": info["corners_px"][i], "camera_mm": info["corners_cam_mm"][i],
                         "desk_cm": info["corners_desk_cm"][i]} for i in range(4)],
                    "created": datetime.now().isoformat(timespec="seconds"),
                    "camera": f"UVC {args.camera!r} + OpenNI2 depth (ArUco marker, no D2C)",
                    "origin": {"paper_offset_cm": [float(origin[0]), float(origin[1])], "paper_yaw_deg": yaw},
                    "color_intrinsics": color_intr,
                    "marker": {"dictionary": "DICT_4X4_50", "id": int(mid),
                               "side_cm": marker_x, "size_xy_cm": [marker_x, marker_y],
                               "phone_height_cm": float(args.phone_height_cm),
                               "plane_rms_mm": info["plane_rms_mm"], "plane_points": info["plane_points"]},
                    "axis_convention": AXIS_CONVENTION,
                }
                write_state(out_path, payload, indent=2)
                print(f"[marker] 标定成功：残差均值 {calib.residual_mm['mean']}mm、最大 {calib.residual_mm['max']}mm")
                print(f"[marker] 已写入 {out_path}")
                if args.auto_continue:
                    return 0
                # 结果窗口一直停留，按 Q/ESC 或关闭窗口才退出
                res = overlay(image0, px, f"T ok: rms={calib.residual_mm['mean']}mm max={calib.residual_mm['max']}mm",
                              True, "Press Q/ESC or close this window to exit")
                cv2.imshow(rwin, res)
                while True:
                    k2 = cv2.waitKey(30) & 0xFF
                    if k2 in (27, ord("q"), ord("Q")):
                        break
                    try:
                        if cv2.getWindowProperty(rwin, cv2.WND_PROP_VISIBLE) < 1:
                            break
                    except cv2.error:
                        break
                return 0
    except Exception as exc:
        print(f"[marker] 出错：{exc}")
        return 1
    finally:
        try:
            src.close()
        except Exception:
            pass
        try:
            ds.close()
        except Exception:
            pass
        try:
            cv2.destroyAllWindows()
        except Exception:
            pass
    return 1


if __name__ == "__main__":
    raise SystemExit(main())
