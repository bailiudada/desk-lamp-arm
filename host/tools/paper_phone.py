"""实时识别手机相对 A4 纸的位置，并写入 JSON。

前置：先跑一次 ``tools/paper_calib.py`` 点 4 个纸角，得到 ``host/calib/paper_a4.json``。

用法::

    cd host
    python tools/paper_phone.py                 # 持续运行，JSON 每 0.5s 原子覆盖
    python tools/paper_phone.py --once          # 只取一帧，写完 JSON 退出
    python tools/paper_phone.py --target 手机 --every 0.5

输出文件（默认）::

    host/runs/paper_phone.json      最新一帧的纸面坐标（原子覆盖，不会读到半截）
    host/runs/paper_phone.png       最新一帧的标注图
    host/runs/paper_phone.jsonl     可选，加 --jsonl 才追加历史

JSON 结构（关键字段）::

    paper.size_cm = [29.7, 21.0]，origin = center，
    x_axis = 长边 P0→P1，y_axis = 短边 P0→P3，unit = cm
    phone = {present, x, y, distance_cm, in_paper, ...}
    detections[] = 这一帧所有检测物在纸面上的 x/y

手机平放在纸上时，用检测框中心像素经纸面标定的射影变换得到 (x, y)；
``in_paper=false`` 表示中心投到纸面后落在纸外（手机没放好、标定过期或相机挪了）。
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

from lamp_host.video.source import UvcSource
from lamp_host.vision.paper import PaperCalibration, paper_report
from lamp_host.vision.statefile import write_state
from lamp_host.vision.yolo import YoloDetector


def draw_overlay(image, calib: PaperCalibration, report: dict):
    vis = image.copy()
    pts = [(int(round(u)), int(round(v))) for u, v in calib.corners_px]
    cv2.polylines(vis, [np.array(pts, dtype="int32")],
                  True, (0, 255, 255), 2)
    for i, (u, v) in enumerate(pts):
        cv2.circle(vis, (u, v), 5, (0, 0, 255), -1)
        cv2.putText(vis, f"P{i}", (u + 6, v - 6),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2)
    ox, oy = calib.to_pixel(0.0, 0.0)
    cv2.drawMarker(vis, (int(round(ox)), int(round(oy))),
                   (0, 255, 0), cv2.MARKER_CROSS, 16, 2)
    ph0 = report.get("phone", {})
    for d in report.get("detections", []):
        x1, y1, x2, y2 = d["box"]
        is_phone = bool(ph0.get("present") and d["name"] == ph0.get("name")
                        and d["box"] == ph0.get("box"))
        color = (0, 0, 255) if is_phone else (0, 200, 255)
        cv2.rectangle(vis, (x1, y1), (x2, y2), color, 2)
        label = f"{d['x']:.1f},{d['y']:.1f}cm"
        cv2.putText(vis, label, (x1, max(14, y1 - 6)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.55, color, 2)
        cu, cv_ = d["center_px"]
        cv2.circle(vis, (int(round(cu)), int(round(cv_))), 4, color, -1)
    ph = report.get("phone", {})
    if ph.get("present"):
        text = f"phone: x={ph['x']:.1f} y={ph['y']:.1f} cm  in_paper={ph['in_paper']}"
    else:
        text = "phone: not found"
    cv2.putText(vis, text, (10, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (0, 255, 0), 2)
    return vis


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--camera", default="astra",
                    help="UVC 彩色相机：序号 / 设备名片段（默认 astra）")
    ap.add_argument("--width", type=int, default=640)
    ap.add_argument("--height", type=int, default=480)
    ap.add_argument("--calib", default=str(ROOT / "calib" / "paper_a4.json"))
    ap.add_argument("--out", default=str(ROOT / "runs" / "paper_phone.json"))
    ap.add_argument("--image", default=str(ROOT / "runs" / "paper_phone.png"))
    ap.add_argument("--jsonl", default=None, help="可选：每次写 JSON 时追加一行历史")
    ap.add_argument("--target", default="手机", help="要报告的目标类名（中文，如 手机）")
    ap.add_argument("--model", default=None,
                    help="YOLO 权重（默认 host/yolo11n.pt，找不到时交给 ultralytics 处理）")
    ap.add_argument("--conf", type=float, default=0.25)
    ap.add_argument("--imgsz", type=int, default=640)
    ap.add_argument("--every", type=float, default=0.5, help="JSON/图片刷新间隔（秒）")
    ap.add_argument("--once", action="store_true", help="取一帧就退出")
    ap.add_argument("--duration", type=float, default=0.0, help="运行几秒后退出（0=一直跑）")
    ap.add_argument("--no-window", action="store_true", help="不弹窗口")
    args = ap.parse_args()

    calib_path = Path(args.calib)
    if not calib_path.exists():
        print(f"[失败] 找不到纸面标定文件：{calib_path}")
        print("先运行：python tools/paper_calib.py   （在画面里依次点 4 个纸角 P0→P1→P2→P3）")
        return 2
    calib = PaperCalibration.load(calib_path)

    out_path = Path(args.out)
    img_path = Path(args.image)
    jsonl_path = Path(args.jsonl) if args.jsonl else None
    print(f"[paper] 标定：{calib_path}")
    print(f"[paper] 输出 JSON：{out_path.resolve()}")
    print(f"[paper] 标注图：{img_path.resolve()}")
    print("[paper] 原点=纸中心，x=长边 P0→P1，y=短边 P0→P3，单位 cm；Ctrl+C 退出")

    src = UvcSource(args.camera, width=args.width, height=args.height, fps=30.0)
    src.open()
    det = None
    try:
        first = src.read(timeout=25.0)
        if first is None:
            print(f"[失败] 相机 {args.camera!r} 取不到帧（被占用或驱动异常）")
            return 1
        model = args.model
        if model is None:
            cand = ROOT / "yolo11n.pt"
            model = str(cand) if cand.exists() else "yolo11n.pt"
        det = YoloDetector(model=model, conf=args.conf, imgsz=args.imgsz)
        t0 = time.time()
        last_write = 0.0
        last_print = 0.0
        last_report = None
        while True:
            fr = first if last_report is None else src.read(timeout=1.0)
            if fr is None:
                if args.once or (args.duration and time.time() - t0 >= args.duration):
                    break
                continue
            image = fr.image
            h, w = image.shape[:2]
            detections = det.detect(image)
            items = [{"name": d.name, "conf": d.conf,
                      "box": list(d.box) if d.box else None} for d in detections]
            report = paper_report(items, calib, target=args.target,
                                  frame_size=(w, h), ts=time.time())
            last_report = report
            now = time.time()
            if args.once or now - last_write >= args.every:
                write_state(out_path, report, indent=2)
                cv2.imwrite(str(img_path), draw_overlay(image, calib, report))
                if jsonl_path is not None:
                    jsonl_path.parent.mkdir(parents=True, exist_ok=True)
                    with open(jsonl_path, "a", encoding="utf-8") as f:
                        f.write(json.dumps(report, ensure_ascii=False) + "\n")
                last_write = now
            if now - last_print >= 1.0 or args.once:
                ph = report["phone"]
                if ph.get("present"):
                    print(f"[paper] {args.target}: x={ph['x']} cm, y={ph['y']} cm, "
                          f"距纸中心 {ph['distance_cm']} cm, in_paper={ph['in_paper']}")
                else:
                    print(f"[paper] 未检测到 {args.target}（当前检测类："
                          f"{[d['name'] for d in report['detections']] or '无'}）")
                last_print = now
            if not args.no_window:
                cv2.imshow("paper phone", draw_overlay(image, calib, report))
                key = cv2.waitKey(1) & 0xFF
                if key in (ord("q"), 27):
                    break
            if args.once:
                break
            if args.duration and time.time() - t0 >= args.duration:
                break
        if last_report is None:
            print("[失败] 没有取到任何可用帧")
            return 1
        print(f"[paper] 已写入：{out_path.resolve()}")
        print(json.dumps(last_report.get("phone"), ensure_ascii=False, indent=2))
        return 0
    except KeyboardInterrupt:
        print(f"\n[paper] 已停止；最后一次 JSON：{out_path.resolve()}")
        return 0
    finally:
        if det is not None:
            det.close()
        src.close()
        if not args.no_window:
            cv2.destroyAllWindows()


if __name__ == "__main__":
    raise SystemExit(main())
