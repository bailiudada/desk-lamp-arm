"""手机（或任意 COCO 物品）相对摄像头的位置/距离一次性探针。

流程：UVC 彩色取一帧 → YOLO 检测 → OpenNI 深度取一帧 → 按框取深度中位数
→ 相机系坐标（cm）+ 直线距离，终端打印 JSON，并保存一张标注图。

注意
----
* 彩色与深度目前**未做 D2C 对齐**：这里只用「彩色视场角换算到深度像素」的
  近似映射（两台镜头光轴近似平行）。等接入 D2C / 标定后再替换。
* Astra Pro 深度近距保护约 0.6m：手机离镜头太近时框内深度全 0，会如实报
  ``no_depth``，不会瞎编距离。
* 彩色为 UVC（UvcSource，默认按名找 astra；DSHOW 优先、MSMF 兜底），
  深度为 OpenNI2；两者是不同的 USB 设备，取帧顺序先彩色后深度，避免同时占用。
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
from lamp_host.vision.base import Detection
from lamp_host.vision.depth import OpenNIDepthSource, camera_point, sample_depth
from lamp_host.vision.yolo import YoloDetector

# 彩色视场角（ASTRA PRO 规格表）：H 80.9° / V 51.7°
COLOR_HFOV_DEG = 80.9
COLOR_VFOV_DEG = 51.7


def grab_color(index, width: int = 640, height: int = 480, fps: int = 30,
               timeout_s: float = 25.0) -> np.ndarray | None:
    src = UvcSource(index, width=width, height=height, fps=fps)
    src.open()
    try:
        fr = src.read(timeout=timeout_s)
        return None if fr is None else fr.image
    finally:
        src.close()


def grab_depth(dll_dir: str | None, width: int = 640, height: int = 480,
               timeout_s: float = 5.0):
    src = OpenNIDepthSource(dll_dir=dll_dir)
    src.open()
    df = None
    try:
        t0 = time.time()
        while time.time() - t0 < timeout_s:
            _, df = src.read()
            if df is not None:
                break
    finally:
        src.close()
    return df


def color_to_depth_point(u: float, v: float, w: int, h: int, fx_d: float,
                         fy_d: float, cx_d: float, cy_d: float):
    """彩色像素 → 深度像素（FOV 比例近似，含光轴平行假设）。"""
    fx_c = w / (2.0 * np.tan(np.radians(COLOR_HFOV_DEG) / 2.0))
    fy_c = h / (2.0 * np.tan(np.radians(COLOR_VFOV_DEG) / 2.0))
    xn = (u - w / 2.0) / fx_c
    yn = (v - h / 2.0) / fy_c
    return cx_d + xn * fx_d, cy_d + yn * fy_d


def color_box_to_depth_box(box, w: int, h: int, intr) -> tuple[int, int, int, int]:
    x1, y1, x2, y2 = box
    u1, v1 = color_to_depth_point(x1, y1, w, h, intr.fx, intr.fy, intr.cx, intr.cy)
    u2, v2 = color_to_depth_point(x2, y2, w, h, intr.fx, intr.fy, intr.cx, intr.cy)
    return (max(0, int(u1)), max(0, int(v1)),
            min(intr.width, int(round(u2))), min(intr.height, int(round(v2))))


def measure(detection: Detection, w: int, h: int, depth_mm, intr,
            max_mm: float = 8000.0, min_points: int = 30, step: int = 2) -> dict:
    box_d = color_box_to_depth_box(detection.box, w, h, intr)
    z_mm, n = sample_depth(depth_mm, box_d, max_mm=max_mm, step=step)
    if z_mm is None or n < min_points:
        return {"valid": False, "reason": "no_depth" if n == 0 else "sparse",
                "n_points": int(n), "box_depth": list(box_d)}
    # 用框内点云中位数反投影；x/y 取点云均值更稳
    x1, y1, x2, y2 = box_d
    region = depth_mm[y1:y2:step, x1:x2:step]
    valid = (region > 0) & (region < max_mm)
    us = np.arange(x1, x2, step, dtype=np.float64)
    vs = np.arange(y1, y2, step, dtype=np.float64)
    uu, vv = np.meshgrid(us, vs)
    zc = region[valid].astype(np.float64) / 1000.0
    xc = (uu[valid] - intr.cx) * zc / intr.fx
    yc = (vv[valid] - intr.cy) * zc / intr.fy
    x_cm = float(np.median(xc) * 100.0)
    y_cm = float(np.median(yc) * 100.0)
    z_cm = float(np.median(zc) * 100.0)
    dist_cm = float(np.sqrt(x_cm ** 2 + y_cm ** 2 + z_cm ** 2))
    return {"valid": True, "reason": None, "n_points": int(n),
            "box_depth": list(box_d),
            "camera_cm": {"x": round(x_cm, 1), "y": round(y_cm, 1), "z": round(z_cm, 1)},
            "distance_cm": round(dist_cm, 1),
            "median_depth_mm": round(float(z_mm), 1)}


def run(target: str, color_index, dll_dir: str | None, model: str,
        conf: float, out_path: str, imgsz: int = 640) -> dict:
    frame = grab_color(color_index)
    if frame is None:
        raise RuntimeError(f"UVC 彩色相机 index={color_index} 取不到帧（被占用或驱动异常）")
    h, w = frame.shape[:2]

    det = YoloDetector(model=model, conf=conf, imgsz=imgsz)
    try:
        detections = det.detect(frame)
    finally:
        det.close()

    df = grab_depth(dll_dir)
    if df is None:
        raise RuntimeError("OpenNI 深度取不到帧")
    intr, depth_mm = df.intr, df.depth_mm

    items = []
    for d in detections:
        m = measure(d, w, h, depth_mm, intr)
        items.append({"name": d.name, "conf": round(float(d.conf), 3),
                      "box": list(d.box), **m})

    result = {
        "source": "vision",
        "ts": round(time.time(), 3),
        "frame": {"width": w, "height": h},
        "target": target,
        "camera": "uvc=%r + openni2 depth (未做 D2C)" % (color_index,),
        "depth_intrinsics": intr.to_dict(),
        "detections": items,
        "found": [it for it in items if it["name"] == target],
    }

    vis = frame.copy()
    for it in items:
        x1, y1, x2, y2 = it["box"]
        color = (0, 255, 0) if it["name"] == target and it["valid"] else (0, 200, 255)
        cv2.rectangle(vis, (x1, y1), (x2, y2), color, 2)
        label = it["name"]
        if it["valid"]:
            label += f" {it['distance_cm']:.0f}cm"
        else:
            label += f" ({it['reason']})"
        cv2.putText(vis, label, (x1, max(12, y1 - 6)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, color, 2)
    out = Path(out_path)
    out.parent.mkdir(parents=True, exist_ok=True)
    cv2.imwrite(str(out), vis)
    result["image"] = str(out)
    return result


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--target", default="手机", help="要报告的目标类名（中文名，如 手机/杯子/书）")
    ap.add_argument("--color-index", default="astra",
                    help="UVC 彩色相机：序号 / 设备名片段（默认 astra）")
    ap.add_argument("--dll-dir", default=None, help="OpenNI2.dll 所在目录")
    ap.add_argument("--model", default=str(ROOT / "yolo11n.pt"), help="YOLO 权重")
    ap.add_argument("--conf", type=float, default=0.25)
    ap.add_argument("--imgsz", type=int, default=640)
    ap.add_argument("--out", default=str(ROOT / "runs" / "phone_demo.png"))
    args = ap.parse_args()
    try:
        res = run(args.target, args.color_index, args.dll_dir, args.model,
                  args.conf, args.out, args.imgsz)
    except Exception as e:
        print(f"[失败] {type(e).__name__}: {e}")
        return 1
    print(json.dumps(res, ensure_ascii=False, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
