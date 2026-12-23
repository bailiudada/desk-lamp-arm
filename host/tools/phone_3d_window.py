"""实时测试窗口：摄像头画面 + A4 纸框 + 手机框 + 手机三维坐标（相机系）。

- 彩色：UVC（Astra Pro，默认按名 ``astra``）。
- 深度：OpenNI2（老款 Astra Pro），用 ``--dll-dir`` 指向 OpenNI2.dll 所在目录
  （即 SDK 的 ``Win64-Release\\sdk\\libs``）。
- 纸张：``paper_detect.detect_a4`` 自动识别 A4 纸，画青色四边形。
- 手机：YOLO 检测（默认类名 ``手机``），用框内深度点云中位数反投影得到
  相机系三维坐标 (x 右 / y 下 / z 向前，单位 cm) 和直线距离。
- 彩色与深度**未做 D2C 对齐**：用彩色视场角（H 80.9°/V 51.7°）把彩色框换算到
  深度像素，仅近似；Astra 深度近距保护约 0.6 m，太近会显示 no_depth。

窗口按键：q / ESC 退出；a 立即重新识别纸张；s 保存一张截图。
"""
from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))
TOOLS = Path(__file__).resolve().parent
if str(TOOLS) not in sys.path:
    sys.path.insert(0, str(TOOLS))

from lamp_host.video.source import UvcSource
from lamp_host.vision.depth import OpenNIDepthSource
from lamp_host.vision.paper_detect import detect_a4
from lamp_host.vision.statefile import write_state
from lamp_host.vision.yolo import YoloDetector
from phone_probe import measure


def draw(image, detections, paper, phone_info, target, paper_age):
    vis = image.copy()
    # 纸张：青色四边形 + 顶点
    if paper is not None:
        pts = [(int(round(u)), int(round(v))) for u, v in paper]
        cv2.polylines(vis, [np.array(pts, dtype="int32")], True, (255, 255, 0), 2)
        for i, (u, v) in enumerate(pts):
            cv2.circle(vis, (u, v), 4, (255, 255, 0), -1)
            cv2.putText(vis, f"P{i}", (u + 5, v - 5),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 0), 1)
        cx = int(round(sum(p[0] for p in pts) / 4.0))
        cy = int(round(sum(p[1] for p in pts) / 4.0))
        cv2.drawMarker(vis, (cx, cy), (255, 255, 0), cv2.MARKER_CROSS, 14, 2)
        cv2.putText(vis, "A4 paper", (pts[0][0], max(14, pts[0][1] - 8)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 0), 2)
    # 所有检测框；目标手机用红色
    for d in detections:
        if not d.box:
            continue
        x1, y1, x2, y2 = d.box
        is_phone = (d.name == target)
        color = (0, 0, 255) if is_phone else (0, 200, 255)
        cv2.rectangle(vis, (x1, y1), (x2, y2), color, 3 if is_phone else 1)
        label = f"{d.name} {d.conf:.2f}"
        if is_phone and phone_info is not None:
            if phone_info.get("valid"):
                c = phone_info["camera_cm"]
                label = (f"PHONE x={c['x']:.1f} y={c['y']:.1f} z={c['z']:.1f} cm "
                         f"d={phone_info['distance_cm']:.1f} cm")
            else:
                label = f"PHONE ({phone_info.get('reason')})"
        cv2.putText(vis, label, (max(0, x1), max(14, y1 - 6)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.55, color, 2)
    # 顶部状态文字
    if phone_info is None:
        if any(d.name == target for d in detections):
            top = f"{target}: found but no depth frame"
        else:
            top = f"{target}: NOT detected"
        col = (0, 0, 255)
    elif phone_info.get("valid"):
        c = phone_info["camera_cm"]
        top = (f"{target} 3D (camera, cm): x={c['x']:.1f}  y={c['y']:.1f}  z={c['z']:.1f}"
               f"   dist={phone_info['distance_cm']:.1f} cm")
        col = (0, 255, 0)
    else:
        top = f"{target}: depth invalid ({phone_info.get('reason')}, n={phone_info.get('n_points')})"
        col = (0, 0, 255)
    cv2.putText(vis, top, (10, 26), cv2.FONT_HERSHEY_SIMPLEX, 0.62, col, 2)
    sub = "camera frame: x=right y=down z=forward (cm)"
    if paper is None:
        sub += "   | A4: not detected"
    elif paper_age is not None:
        sub += f"   | A4 age {paper_age:.1f}s"
    cv2.putText(vis, sub, (10, 50), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)
    cv2.putText(vis, "q=quit  a=redetect A4  s=save", (10, 470),
                cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)
    return vis


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--camera", default="astra", help="UVC 彩色相机：序号 / 名称片段")
    ap.add_argument("--dll-dir", default=None, help="OpenNI2.dll 所在目录")
    ap.add_argument("--target", default="手机", help="要显示三维坐标的类名（中文）")
    ap.add_argument("--model", default=None, help="YOLO 权重（默认 host/yolo11n.pt）")
    ap.add_argument("--conf", type=float, default=0.25)
    ap.add_argument("--imgsz", type=int, default=640)
    ap.add_argument("--width", type=int, default=640)
    ap.add_argument("--height", type=int, default=480)
    ap.add_argument("--paper-every", type=float, default=0.5, help="自动识别 A4 的间隔（秒）")
    ap.add_argument("--out", default=str(ROOT / "runs" / "phone_3d.json"))
    ap.add_argument("--image", default=str(ROOT / "runs" / "phone_3d.png"))
    ap.add_argument("--duration", type=float, default=0.0, help="运行几秒后退出（0=一直跑）")
    ap.add_argument("--no-window", action="store_true")
    args = ap.parse_args()

    model = args.model
    if model is None:
        cand = ROOT / "yolo11n.pt"
        model = str(cand) if cand.exists() else "yolo11n.pt"

    src = UvcSource(args.camera, width=args.width, height=args.height, fps=30.0)
    src.open()
    ds = OpenNIDepthSource(dll_dir=args.dll_dir)
    ds.open()
    det = YoloDetector(model=model, conf=args.conf, imgsz=args.imgsz)
    out_path, img_path = Path(args.out), Path(args.image)
    t0 = time.time()
    last_write = 0.0
    last_print = 0.0
    last_paper_t = -1e9
    paper = None
    paper_ts = None
    last_payload = None
    try:
        while True:
            fr = src.read(timeout=1.0)
            if fr is None:
                if args.duration and time.time() - t0 >= args.duration:
                    break
                continue
            image = fr.image
            now = time.time()
            _, df = ds.read()
            depth_mm = df.depth_mm if df is not None else None
            intr = df.intr if df is not None else None
            detections = det.detect(image)

            if now - last_paper_t >= args.paper_every:
                hit = detect_a4(image)
                last_paper_t = now
                if hit is not None:
                    paper = hit
                    paper_ts = now
                elif paper_ts is None or now - paper_ts > 3.0:
                    paper = None

            phone_det = None
            for d in detections:
                if d.name == args.target and (phone_det is None or d.conf > phone_det.conf):
                    phone_det = d
            phone_info = None
            if phone_det is not None:
                phone_info = measure(phone_det, image.shape[1], image.shape[0],
                                     depth_mm, intr) if (depth_mm is not None and intr is not None) \
                    else {"valid": False, "reason": "no_depth", "n_points": 0}
            paper_age = None if paper_ts is None else now - paper_ts

            payload = {
                "source": "vision/phone_3d_window",
                "ts": round(now, 3),
                "frame": {"width": image.shape[1], "height": image.shape[0]},
                "paper": None if paper is None else {
                    "corners_px": [[round(float(u), 1), round(float(v), 1)] for u, v in paper],
                    "age_s": None if paper_age is None else round(paper_age, 2),
                },
                "phone": None if phone_info is None else {
                    "name": args.target,
                    "conf": round(float(phone_det.conf), 3),
                    "box": list(phone_det.box) if phone_det.box else None,
                    **phone_info,
                },
                "detections": [{"name": d.name, "conf": round(float(d.conf), 3),
                                "box": list(d.box) if d.box else None} for d in detections],
                "depth_intrinsics": None if intr is None else intr.to_dict(),
                "note": "彩色/深度未做D2C对齐（FOV近似映射）；相机系 x右 y下 z前，单位cm",
            }
            last_payload = payload

            wrote = False
            if now - last_write >= 0.5:
                try:
                    write_state(out_path, payload, indent=2)
                except OSError:
                    pass
                last_write = now
                wrote = True

            if now - last_print >= 1.0:
                if phone_info is None:
                    print(f"[3d] 未检测到 {args.target}；纸张={'有' if paper else '无'}"
                          f"；检测类={[d.name for d in detections] or '无'}", flush=True)
                elif phone_info.get("valid"):
                    c = phone_info["camera_cm"]
                    print(f"[3d] {args.target}: x={c['x']} y={c['y']} z={c['z']} cm,"
                          f" 距离 {phone_info['distance_cm']} cm, n={phone_info['n_points']}",
                          flush=True)
                else:
                    print(f"[3d] {args.target}: 无有效深度 ({phone_info.get('reason')},"
                          f" n={phone_info.get('n_points')})", flush=True)
                last_print = now

            vis = draw(image, detections, paper, phone_info, args.target, paper_age)
            if wrote:
                # 只在写盘间隔附近更新截图文件，避免每帧写磁盘
                try:
                    cv2.imwrite(str(img_path), vis)
                except Exception:
                    pass
            if not args.no_window:
                cv2.imshow("phone 3D (q quit)", vis)
                key = cv2.waitKey(1) & 0xFF
                if key in (ord("q"), 27):
                    break
                if key == ord("a"):
                    hit = detect_a4(image, debug=True)
                    if hit is None:
                        print("[3d] 自动识别 A4 失败", flush=True)
                    else:
                        paper = hit
                        paper_ts = time.time()
                        print(f"[3d] 重新识别 A4：{paper}", flush=True)
                if key == ord("s"):
                    cv2.imwrite(str(img_path), vis)
                    print(f"[3d] 截图已保存：{img_path}", flush=True)
            if args.duration and time.time() - t0 >= args.duration:
                break
            if args.no_window and args.duration <= 0:
                break
        if last_payload is not None:
            try:
                write_state(out_path, last_payload, indent=2)
            except OSError:
                pass
            print(f"[3d] 已写入：{out_path.resolve()}", flush=True)
        return 0
    except KeyboardInterrupt:
        print(f"\n[3d] 停止；最后一次 JSON：{out_path.resolve()}", flush=True)
        return 0
    finally:
        det.close()
        ds.close()
        src.close()
        if not args.no_window:
            cv2.destroyAllWindows()


if __name__ == "__main__":
    raise SystemExit(main())
