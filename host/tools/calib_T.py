"""4×4 外参 T 标定工具（A4 纸辅助，S02 / 规范 §5）。

用法（彩色 + 深度相机已就绪）::

    cd host
    python -X utf8 tools/calib_T.py                       # 先开实时预览窗口摆纸：绿框=找到A4，空格/C=标定，Q=退出
    python -X utf8 tools/calib_T.py --no-window           # 不开窗口，直接抓一帧自动找纸并标定（无头/脚本）
    python -X utf8 tools/calib_T.py --paper-origin 10 0   # 纸中心在底座轴前 10cm
    python -X utf8 tools/calib_T.py --paper-origin 10 0 --paper-yaw 90
    python -X utf8 tools/calib_T.py --image runs/frame.png --corners "u,v;u,v;u,v;u,v"

约定
----
* 把 A4 纸（29.7×21.0 cm）**平放**在桌面上（不要折/翘）。轴向约定：+x 沿长边、
  +y 沿短边，**两个正方向都指向相机侧**（P2 是离相机最近的纸角）；工具会自动整理角点方向。
* 做法 A（纸与灯座同桌面、同朝向，只有 xy 平移）：纸中心在灯座桌面系（原点=底座旋转轴∩
  桌面，x 前 / y 左）里的坐标写进 ``settings.yaml`` 的 ``calibration.paper_offset_cm``，
  偏航角写 ``calibration.paper_yaw_deg``；工具默认读这里。当前测试值 ``[0.0, 0.0]`` 表示
  纸中心与灯座轴投影重合（纸张坐标系=灯座桌面系）。也可用 ``--paper-origin X Y`` /
  ``--paper-yaw DEG`` 临时覆盖。
* 相机距纸 ≥0.6 m（Astra 深度近距保护），纸面别过曝反光；白纸白桌看不清边时在下面
  垫一块深色板/本子。
* 产出 ``host/calib/latest_T.json``（含 T、残差、四点、纸摆放），给
  ``demo.py --depth`` / ``VisionEngine`` / runtime 直接读。
"""
from __future__ import annotations

import argparse
import json
import sys
import time
from datetime import datetime
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))


def _imwrite(cv2, path, image) -> bool:
    """cv2.imwrite 在含中文的绝对路径上会静默失败，改用 imencode + tofile。"""
    ok, buf = cv2.imencode(".png", image)
    if not ok:
        return False
    buf.tofile(str(path))
    return True


def _imread(cv2, path):
    """cv2.imread 读不了含中文的路径，用 fromfile + imdecode。"""
    try:
        import numpy as np
        data = np.fromfile(str(path), dtype=np.uint8)
        return cv2.imdecode(data, cv2.IMREAD_COLOR)
    except Exception:
        return None


def _parse_corners(text: str):
    pts = []
    for part in text.split(";"):
        part = part.strip()
        if not part:
            continue
        u, v = part.split(",")
        pts.append((float(u), float(v)))
    if len(pts) != 4:
        raise ValueError("--corners 需要 4 个点，格式 u,v;u,v;u,v;u,v")
    return pts


def _grab_depth(ds, timeout_s: float = 6.0):
    t0 = time.time()
    while time.time() - t0 < timeout_s:
        _, df = ds.read()
        if df is not None:
            return df
    return None


def _pick_by_depth(cands, image, df, cv2, np):
    """用深度平面信息筛 A4 候选：纸在桌面上（水平面），笔记本屏幕等竖直白面会被排除。

    相机大致正立（y 轴朝下），所以桌面法向在相机系里约等于 ±y；
    采样 5 个内部点的深度并拟合平面，法向太"立"或不够共面的候选丢弃。
    """
    from lamp_host.vision.depth import camera_point, color_to_depth_point

    hi, wi = image.shape[:2]
    depth = df.depth_mm
    dh, dw = depth.shape[:2]
    best = None
    for score, corners, name in cands:
        cx = sum(p[0] for p in corners) / 4.0
        cy = sum(p[1] for p in corners) / 4.0
        pts3 = []
        for k in range(5):
            if k == 0:
                u, v = cx, cy
            else:
                p = corners[k - 1]
                u, v = cx + (p[0] - cx) * 0.55, cy + (p[1] - cy) * 0.55
            du, dv = color_to_depth_point(u, v, wi, hi, df.intr)
            ui, vi = int(round(du)), int(round(dv))
            if 0 <= ui < dw and 0 <= vi < dh:
                z = float(depth[vi, ui])
                if 300.0 < z < 6000.0:
                    pts3.append(camera_point(du, dv, z, df.intr))
        if len(pts3) < 4:
            continue
        P = np.asarray(pts3, dtype=float)
        c = P.mean(axis=0)
        try:
            _, _, vt = np.linalg.svd(P - c)
        except Exception:
            continue
        n = vt[-1]
        if abs(float(n[1])) < 0.75:          # 法向应接近相机 y 轴（水平面）
            continue
        resid = float(np.abs((P - c) @ n).mean())
        if resid > 20.0:                     # mm，5 个采样点应共面
            continue
        if best is None or score > best[0]:
            best = (score, corners, name)
    return best


def _live_preview(cv2, np, src, ds, detect_a4, detect_every: float, error_msg=None,
                  detect_candidates=None, pick_by_depth=None):
    """实时预览画面，方便摆 A4 纸：检测到纸就画绿框，空格/C/回车 = 用当前帧标定，Q/ESC = 退出。

    - 空格后会把当前帧和后续几帧的检出角点做中位数，降低单帧抖动；
    - 鼠标左键依次点 4 个纸角可手动指定（自动识别失败时兜底），R 清空；
    - 标定失败信息以红字显示在窗口顶部，窗口保持打开可直接重试。
    返回 (image, corners, depth_frame)；用户退出返回 (None, None, None)。
    """
    from lamp_host.vision.paper_detect import median_corners, order_paper_corners

    win = "calib_T - A4 (SPACE/C=calibrate, L-click 4 corners, R reset, Q=quit)"
    cv2.namedWindow(win, cv2.WINDOW_NORMAL)
    cv2.resizeWindow(win, 640, 480)
    manual = []

    def _on_mouse(event, x, y, flags, param):
        if event == cv2.EVENT_LBUTTONDOWN and len(manual) < 4:
            manual.append((float(x), float(y)))

    cv2.setMouseCallback(win, _on_mouse)
    found = None
    last_detect = 0.0
    msg = error_msg
    try:
        while True:
            fr = src.read(timeout=0.5)
            if fr is None:
                continue
            image = fr.image
            now = time.time()
            if len(manual) == 4:
                found = order_paper_corners(manual)
            elif now - last_detect >= max(0.05, detect_every):
                found = detect_a4(image)
                last_detect = now
            vis = image.copy()
            if found is not None:
                pts = np.array([(int(round(u)), int(round(v))) for u, v in found], dtype="int32")
                cv2.polylines(vis, [pts], True, (0, 255, 0), 2)
                for i, (u, v) in enumerate(pts):
                    cv2.circle(vis, (int(u), int(v)), 4, (0, 255, 0), -1)
                    cv2.putText(vis, f"P{i}", (int(u) + 4, int(v) - 4),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1)
                hint, col = "A4 found -> SPACE / C to calibrate", (0, 255, 0)
            else:
                hint, col = "No A4: put paper flat (dark mat helps) or click 4 corners -> SPACE/C", (0, 0, 255)
            for i, (u, v) in enumerate(manual):
                cv2.circle(vis, (int(u), int(v)), 5, (0, 255, 255), -1)
                cv2.putText(vis, f"M{i}", (int(u) + 5, int(v) - 5),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 1)
            cv2.putText(vis, hint, (10, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.55, col, 2)
            cv2.putText(vis, "Q/ESC quit | L-click add corner | R reset | auto %.2fs" % detect_every,
                        (10, 46), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 0), 1)
            if msg:
                cv2.putText(vis, ("FAILED: " + msg)[:120], (10, 70),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 255), 2)
            cv2.imshow(win, vis)
            key = cv2.waitKey(1) & 0xFF
            if key in (ord("q"), ord("Q"), 27):
                print("[calib] 已退出，未标定")
                return None, None, None
            if key in (ord("r"), ord("R")):
                manual.clear()
                continue
            if key in (13, 32, ord("c"), ord("C")):
                df_cap = _grab_depth(ds)
                if df_cap is None:
                    print("[calib] 深度相机没出帧，稍后再按一次")
                    msg = "depth timeout"
                    continue
                if len(manual) == 4:
                    corners = order_paper_corners(manual)
                else:
                    sets = []

                    def _pick(img):
                        if detect_candidates is not None and pick_by_depth is not None:
                            cands = detect_candidates(img, limit=8)
                            if not cands:
                                return None
                            picked = pick_by_depth(cands, img, df_cap, cv2, np)
                            return None if picked is None else picked[1]
                        return detect_a4(img)

                    c1 = _pick(image)
                    if c1 is not None:
                        sets.append(c1)
                    # 再抓两帧取中位数，压低单帧抖动/偶发偏移
                    for _ in range(2):
                        fr2 = src.read(timeout=0.5)
                        if fr2 is None:
                            break
                        image = fr2.image
                        c2 = _pick(image)
                        if c2 is not None:
                            sets.append(c2)
                    corners = median_corners(sets)
                    if corners is None:
                        print("[detect] 未找到位于桌面的 A4 候选（或深度有效点不足/离相机 <0.6m）")
                if corners is None:
                    fail_path = ROOT / "runs" / "calib_T_fail.png"
                    fail_path.parent.mkdir(parents=True, exist_ok=True)
                    _imwrite(cv2, fail_path, image)
                    print("[calib] 当前帧没找到 A4：把纸放平/垫深色板，摆好再按 SPACE/C（或鼠标点 4 个角）")
                    msg = "A4 not found"
                    continue
                return image, corners, df_cap
    finally:
        try:
            cv2.destroyWindow(win)
        except Exception:
            pass


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--cfg", default=None, help="settings.yaml 路径")
    ap.add_argument("--camera", default="astra", help="UVC 彩色相机：序号或名称片段")
    ap.add_argument("--width", type=int, default=640)
    ap.add_argument("--height", type=int, default=480)
    ap.add_argument("--fps", type=float, default=30.0)
    ap.add_argument("--dll-dir", default=None,
                    help="OpenNI2.dll 所在目录（默认取 vision.depth.openni2_dir / 环境变量）")
    ap.add_argument("--image", default=None,
                    help="用一张已保存的彩色图代替实时彩色（深度仍需相机在线）")
    ap.add_argument("--corners", default=None,
                    help="手动给 4 个纸角像素（P0..P3 顺序），格式 u,v;u,v;u,v;u,v")
    ap.add_argument("--no-window", action="store_true",
                    help="不开实时预览窗口，直接抓一帧标定（无头/脚本模式）")
    ap.add_argument("--detect-every", type=float, default=0.25,
                    help="预览窗口里自动找 A4 的间隔秒数（默认 0.25）")
    ap.add_argument("--paper-origin", nargs=2, type=float, default=None,
                    metavar=("X", "Y"),
                    help="纸中心在灯座桌面系里的 (x, y)，cm；不传则读 settings.yaml 的 calibration.paper_offset_cm")
    ap.add_argument("--paper-yaw", type=float, default=None,
                    help="纸长边相对桌面 +x 的逆时针角度（度）；不传则读 calibration.paper_yaw_deg")
    ap.add_argument("--desk-height", type=float, default=None,
                    help="world.desk_height_cm（默认取 settings，缺省 12.0）")
    ap.add_argument("--out", default=str(ROOT / "calib" / "latest_T.json"))
    ap.add_argument("--save-frame", default=str(ROOT / "runs" / "calib_T_frame.png"),
                    help="把这一帧和纸角点存图，方便复查")
    args = ap.parse_args(argv)

    try:
        import cv2
        import numpy as np
    except Exception as exc:                     # pragma: no cover - 环境问题
        print(f"[calib] 需要 opencv + numpy：{exc}")
        return 2

    from lamp_host.config import settings
    from lamp_host.video.source import UvcSource
    from lamp_host.vision.calibrate import calibrate_from_paper
    from lamp_host.vision.depth import OpenNIDepthSource
    from lamp_host.vision.paper_detect import detect_a4, detect_a4_candidates

    cfg = settings.load(args.cfg)
    # 做法 A：纸与灯座同桌面、同朝向，只有 xy 平移；改 settings.yaml 的 calibration 段即可
    cb = settings.get(cfg, "calibration", {}) or {}
    if args.paper_origin is not None:
        origin = (float(args.paper_origin[0]), float(args.paper_origin[1]))
    else:
        off = cb.get("paper_offset_cm", [0.0, 0.0]) or [0.0, 0.0]
        origin = (float(off[0]), float(off[1]))
    if args.paper_yaw is not None:
        paper_yaw = float(args.paper_yaw)
    else:
        paper_yaw = float(cb.get("paper_yaw_deg", 0.0) or 0.0)
    v = settings.get(cfg, "vision", {}) or {}
    try:
        cfg_h = float(settings.get(cfg, "world", {}).get("desk_height_cm", 12.0))
    except Exception:
        cfg_h = 12.0
    desk_h = float(args.desk_height) if args.desk_height is not None else cfg_h

    # ---- 深度 + 彩色采集（默认开实时预览窗口摆纸，--no-window 无头）----
    dcfg = v.get("depth", {}) or {}
    dll_dir = args.dll_dir or dcfg.get("openni2_dir")
    hfov0 = float(dcfg.get("color_hfov_deg", 80.9))
    vfov0 = float(dcfg.get("color_vfov_deg", 51.7))
    ds = OpenNIDepthSource(dll_dir=dll_dir)
    try:
        ds.open()
    except Exception as exc:
        print(f"[calib] 打不开 OpenNI2 深度相机：{exc}")
        print("        检查驱动/OPENNI2_REDIST，或加 --dll-dir <…\\Win64-Release\\sdk\\libs>")
        return 2

    live = (not args.no_window) and (not args.image) and (not args.corners)
    src = None
    image = None
    corners = None
    df = None
    calib = info = None

    def _no_corners(img):
        fail_path = ROOT / "runs" / "calib_T_fail.png"
        fail_path.parent.mkdir(parents=True, exist_ok=True)
        _imwrite(cv2, fail_path, img)
        print("[calib] 自动找 A4 纸失败。把白纸摆平/垫深色板，或给出角点重跑：")
        print('        --corners "u0,v0;u1,v1;u2,v2;u3,v3"  '
              "(P0→P1 长边=x+，P0→P3 短边=y+，沿纸边绕一圈)")
        print(f"[calib] 这一帧已存：{fail_path}")

    def _run_calib(img, cs, depth_frame):
        hi, wi = img.shape[:2]
        csi = [(float(u), float(v)) for u, v in cs]
        return calibrate_from_paper(
            csi, (wi, hi), depth_frame, origin_xy=origin, yaw_deg=paper_yaw,
            desk_height_cm=desk_h, hfov_deg=hfov0, vfov_deg=vfov0, fit_fov=True)

    def _auto_corners(img, depth_frame):
        """自动找 A4：多候选 + 深度水平面筛选（排除笔记本屏幕等竖直白面）。"""
        cands = detect_a4_candidates(img, limit=8)
        if not cands:
            print("[detect] 没找到 A4 四边形候选")
            return None
        picked = _pick_by_depth(cands, img, depth_frame, cv2, np)
        if picked is None:
            print("[detect] 候选都不在桌面平面上（例如笔记本屏幕），或深度有效点不足")
            return None
        print(f"[detect] 来源={picked[2]} score={picked[0]:.0f} corners={picked[1]}")
        return picked[1]

    try:
        df = _grab_depth(ds)
        if df is None:
            print("[calib] 深度相机 6 秒内没出帧")
            return 2
        print(f"[calib] 深度内参 fx={df.intr.fx:.2f} fy={df.intr.fy:.2f} "
              f"cx={df.intr.cx:.2f} cy={df.intr.cy:.2f}")

        if args.image:
            image = _imread(cv2, args.image)
            if image is None:
                print(f"[calib] 读不出图片：{args.image}")
                return 2
            corners = _parse_corners(args.corners) if args.corners else _auto_corners(image, df)
            if corners is None:
                _no_corners(image)
                return 2
            try:
                calib, info = _run_calib(image, corners, df)
            except ValueError as exc:
                print(f"[calib] 标定失败：{exc}")
                return 2
        elif live:
            src = UvcSource(args.camera, width=args.width, height=args.height, fps=args.fps)
            src.open()
            print("[calib] 预览窗口已打开：把 A4 纸平放，出现绿框后按 空格/C 标定；"
                  "鼠标左键可依次点 4 个纸角手动指定，R 重置，Q/ESC 退出")
            err = None
            while True:
                image, corners, df = _live_preview(cv2, np, src, ds, detect_a4,
                                                   args.detect_every, error_msg=err,
                                                   detect_candidates=detect_a4_candidates,
                                                   pick_by_depth=_pick_by_depth)
                if image is None:
                    return 0
                try:
                    calib, info = _run_calib(image, corners, df)
                    break
                except ValueError as exc:
                    print(f"[calib] 标定失败：{exc}；请调整后重新按 空格/C（或鼠标点角点）")
                    err = str(exc)
                    continue
        else:
            src = UvcSource(args.camera, width=args.width, height=args.height, fps=args.fps)
            src.open()
            fr = src.read(timeout=25.0)
            if fr is None:
                print(f"[calib] 打不开或取不到彩色摄像头 {args.camera!r}")
                return 2
            image = fr.image
            corners = _parse_corners(args.corners) if args.corners else _auto_corners(image, df)
            if corners is None:
                _no_corners(image)
                return 2
            try:
                calib, info = _run_calib(image, corners, df)
            except ValueError as exc:
                print(f"[calib] 标定失败：{exc}")
                return 2
    finally:
        if src is not None:
            try:
                src.close()
            except Exception:
                pass
        try:
            ds.close()
        except Exception:
            pass

    h, w = image.shape[:2]
    # 约定（右手系、z 向上）：+x（长边）指向相机侧，P2 是离相机最近的纸角；
    # +y 由右手定则 y=z×x 决定：flip_y 时取短边 P0→P3 的反方向，保证 +z 朝上
    corners = [(float(u), float(v)) for u, v in info["corners_color_px"]]
    flipped = bool(info.get("paper_axis_flipped", False))
    y_sign = -1.0 if flipped else 1.0

    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    payload = {
        "frame": "desk",
        "unit_in": "mm",
        "unit_out": "cm",
        "desk_height_cm": desk_h,
        "T": [[round(float(x), 8) for x in row] for row in calib.matrix.tolist()],
        "rms_mm": calib.residual_mm["mean"],
        "max_mm": calib.residual_mm["max"],
        "residual_mm": calib.residual_mm,
        "points": [
            {"px": info["corners_color_px"][i],
             "depth_px": info["corners_depth_px"][i],
             "camera_mm": info["corners_cam_mm"][i],
             "desk_cm": info["corners_desk_cm"][i]}
            for i in range(4)
        ],
        "created": datetime.now().isoformat(timespec="seconds"),
        "camera": f"UVC {args.camera!r} + OpenNI2 depth (no D2C; FOV approx)",
        "origin": {"paper_center_cm": [origin[0], origin[1]],
                   "paper_yaw_deg": paper_yaw},
        "color_fov_deg": info.get("color_fov_deg", [hfov0, vfov0]),
        "color_intrinsics": info.get("color_intrinsics"),
        "axis_convention": ("右手系, +z 向上; +x=长边指向相机侧; "
                            "+y=右手定则 y=z×x（flip_y=" + ("true" if flipped else "false") +
                            "，与短边 P0→P3 同线）; P2=离相机最近的纸角; "
                            "xy 偏移=纸中心在灯座桌面系中的位置(cm)"),
        "note": ("纸中心/偏航相对灯座桌面系（原点=底座轴∩桌面，x 前 y 左 z 上，cm）。"
                 "xy 偏移默认取 settings.yaml 的 calibration.paper_offset_cm；"
                 "0,0 时纸中心=灯座轴投影，纸张坐标系与灯座桌面系重合。"),
        "paper": {
            "corners_color_px": info["corners_color_px"],
            "plane_rms_mm": info["plane_rms_mm"],
            "inlier_points": info["inlier_points"],
            "valid_points": info["valid_points"],
        },
    }
    out.write_text(json.dumps(payload, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")

    # ---- 复查图 ----
    frame_path = Path(args.save_frame)
    frame_path.parent.mkdir(parents=True, exist_ok=True)
    vis = image.copy()
    pts = [(int(round(u)), int(round(v))) for u, v in corners]
    cv2.polylines(vis, [np.array(pts, dtype="int32")], True, (255, 255, 0), 2)
    for i, (u, v) in enumerate(pts):
        cv2.circle(vis, (u, v), 4, (255, 255, 0), -1)
        cv2.putText(vis, f"P{i}", (u + 5, v - 5), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 0), 1)
    # 画出 +x / +y 轴向（+y 按右手系，flip 时是 P0→P3 的反方向）
    cx0 = int(round(sum(p[0] for p in pts) / 4.0))
    cy0 = int(round(sum(p[1] for p in pts) / 4.0))
    for (a, b, name, col, sgn) in ((0, 1, "+x", (0, 0, 255), 1.0),
                                   (0, 3, "+y", (255, 0, 0), y_sign)):
        du = (pts[b][0] - pts[a][0]) * sgn
        dv = (pts[b][1] - pts[a][1]) * sgn
        ln = max(1.0, (du * du + dv * dv) ** 0.5)
        ex = int(round(cx0 + du / ln * 70))
        ey = int(round(cy0 + dv / ln * 70))
        cv2.arrowedLine(vis, (cx0, cy0), (ex, ey), col, 2)
        cv2.putText(vis, name, (ex + 2, ey), cv2.FONT_HERSHEY_SIMPLEX, 0.6, col, 2)
    cv2.drawMarker(vis, (cx0, cy0), (255, 0, 255), cv2.MARKER_CROSS, 14, 2)
    cv2.putText(vis, "P2=nearest | +x long edge->camera | +z up (right-handed: y=z cross x)",
                (10, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 255), 1)
    cv2.putText(vis, f"rms={calib.residual_mm['mean']}mm max={calib.residual_mm['max']}mm "
                     f"origin=({origin[0]:.1f},{origin[1]:.1f})cm yaw={paper_yaw:.1f}deg",
                (10, 48), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 0), 2)
    _imwrite(cv2, frame_path, vis)
    if live:
        win_res = "calib_T - result (Q/ESC or close window to exit)"
        try:
            shown = vis.copy()
            cv2.putText(shown, "Done. Press Q/ESC or close this window to exit.",
                        (10, shown.shape[0] - 12), cv2.FONT_HERSHEY_SIMPLEX, 0.55,
                        (0, 255, 0), 2)
            cv2.imshow(win_res, shown)
            while True:
                key = cv2.waitKey(30) & 0xFF
                if key in (ord("q"), ord("Q"), 27):
                    break
                try:
                    if cv2.getWindowProperty(win_res, cv2.WND_PROP_VISIBLE) < 1:
                        break
                except Exception:
                    break
        except Exception:
            pass
        finally:
            try:
                cv2.destroyAllWindows()
            except Exception:
                pass

    if "color_intrinsics" in info and info.get("color_intrinsics"):
        ci = info["color_intrinsics"]
        fh, fv = info.get("color_fov_deg", [hfov0, vfov0])
        print(f"[calib] 彩色内参（A4 自标定）：fx=fy={ci['fx']:.2f} cx={ci['cx']:.2f} "
              f"cy={ci['cy']:.2f}（等效 FOV H {fh:.2f}° / V {fv:.2f}°；"
              f"settings 原值 H {hfov0:.2f}° / V {vfov0:.2f}°）")
        print(f"[calib] A4 矩形拟合残差 {info.get('color_fit_rms_mm', 0)}mm；"
              "已写进 latest_T.json 的 color_intrinsics，engine 会优先用它做彩→深框对齐")
    print(f"[calib] 标定成功：残差均值 {calib.residual_mm['mean']}mm、"
          f"最大 {calib.residual_mm['max']}mm（规范 ≤10/≤15mm）")
    for i, (pc, pd) in enumerate(zip(info["corners_cam_mm"], info["corners_desk_cm"])):
        print(f"  P{i}: 相机 ({pc[0]:.1f}, {pc[1]:.1f}, {pc[2]:.1f}) mm"
              f"  → 桌面 ({pd[0]:.1f}, {pd[1]:.1f}, {pd[2]:.1f}) cm(world, 含h)")
    print(f"[calib] 纸中心在灯座桌面系：({origin[0]:.1f}, {origin[1]:.1f}) cm，"
          f"yaw={paper_yaw}°，h={desk_h} cm")
    print("[calib] 轴向约定：右手系 +z 向上；+x=长边指向相机侧；"
          f"+y=右手定则 y=z×x（flip_y={flipped}）；P2=离相机最近的纸角")
    if origin == (0.0, 0.0) and paper_yaw == 0.0:
        print("[calib] 当前 xy 偏移=0：纸张坐标系与灯座桌面系重合（纸中心=灯座轴投影）。"
              "装配后量好偏移，改 settings.yaml 的 calibration.paper_offset_cm 后重跑即可。")
    else:
        print("[calib] 当前 xy 偏移非 0：输出坐标已在灯座桌面系中（纸张中心已平移）")
    print(f"[calib] 已写入：{out.resolve()}")
    print(f"[calib] 复查图：{frame_path.resolve()}")
    print("[calib] 下一步：cd host && python -X utf8 -m lamp_host.vision.demo "
          "--depth --state runs/desk_state.json")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
