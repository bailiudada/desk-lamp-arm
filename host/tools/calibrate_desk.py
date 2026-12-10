"""桌面四点标定：在照片上点桌子的四个角，生成像素→桌面 cm 的单应 JSON。

用法（在 host/ 下）：

    # 用现成照片；依次点 近左 → 近右 → 远右 → 远左（从相机看过去）
    python tools/calibrate_desk.py --image desk.jpg --width-cm 60 --depth-cm 40

    # 现拍一张再点（--camera 0 = 第一个 UVC 摄像头）
    python tools/calibrate_desk.py --camera 0 --width-cm 60 --depth-cm 40

    # 不想开窗口，直接给四个像素坐标（自动化用）
    python tools/calibrate_desk.py --corners "120,400;520,400;560,180;90,180" \
        --width-cm 60 --depth-cm 40

输出默认 ``config/desk_calib.json``；再把 ``settings.yaml`` 的 ``vision.desk.calib``
改成 ``config/desk_calib.json`` 即可。桌面系约定与固件一致：x 向前（远离人）、
y 向左、z 向上，单位 cm，原点在近边中点。
"""
from __future__ import annotations

import argparse
import sys
from pathlib import Path

import cv2

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from lamp_host.vision.depth import DeskCalibration  # noqa: E402

MAX_WIN = 1200


def _parse_corners(text: str) -> list[tuple[float, float]]:
    pts = []
    for pair in text.split(";"):
        x, y = pair.split(",")
        pts.append((float(x), float(y)))
    if len(pts) != 4:
        raise ValueError("--corners 需要 4 组，用分号隔开：x,y;x,y;x,y;x,y")
    return pts


def _grab(camera: int):
    cap = cv2.VideoCapture(camera, cv2.CAP_DSHOW if sys.platform == "win32" else 0)
    if not cap.isOpened():
        raise SystemExit(f"打不开摄像头 {camera}")
    ok, frame = cap.read()
    cap.release()
    if not ok:
        raise SystemExit("摄像头没读出帧")
    return frame


def _click(frame):
    scale = min(1.0, MAX_WIN / max(frame.shape[1], 1))
    view = cv2.resize(frame, None, fx=scale, fy=scale) if scale < 1 else frame.copy()
    pts: list[tuple[float, float]] = []

    def on_mouse(event, x, y, flags, _):
        if event == cv2.EVENT_LBUTTONDOWN and len(pts) < 4:
            pts.append((x / scale, y / scale))
            cv2.circle(view, (x, y), 6, (0, 0, 255), -1)
            cv2.putText(view, str(len(pts)), (x + 8, y - 8),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2)

    win = "calibrate: click near-left, near-right, far-right, far-left (q to quit)"
    cv2.namedWindow(win)
    cv2.setMouseCallback(win, on_mouse)
    while len(pts) < 4:
        cv2.imshow(win, view)
        if cv2.waitKey(30) & 0xFF in (ord("q"), 27):
            cv2.destroyAllWindows()
            raise SystemExit("已取消")
    cv2.destroyAllWindows()
    return pts


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--image", help="桌面照片路径")
    ap.add_argument("--camera", type=int, help="现拍：摄像头索引")
    ap.add_argument("--corners", help='四点像素 "x,y;x,y;x,y;x,y"')
    ap.add_argument("--width-cm", type=float, default=60.0, help="桌面左右宽")
    ap.add_argument("--depth-cm", type=float, default=40.0, help="桌面纵深")
    ap.add_argument("--out", default="config/desk_calib.json")
    args = ap.parse_args()

    if args.corners:
        pts_px = _parse_corners(args.corners)
    else:
        if args.image:
            frame = cv2.imread(args.image)
            if frame is None:
                raise SystemExit(f"读不到图片：{args.image}")
        elif args.camera is not None:
            frame = _grab(args.camera)
        else:
            raise SystemExit("给 --image / --camera / --corners 其中之一")
        pts_px = _click(frame)

    half, depth = args.width_cm / 2.0, args.depth_cm
    pts_cm = [(0.0, half), (0.0, -half), (depth, -half), (depth, half)]
    cal = DeskCalibration.from_points(pts_px, pts_cm)
    out = cal.save(args.out)
    print(f"已写入 {out}")
    for (u, v), (x, y) in zip(pts_px, pts_cm):
        print(f"  像素({u:.1f},{v:.1f}) -> 桌面({x:.1f},{y:.1f})cm")
    print("下一步：settings.yaml 的 vision.desk.calib 填 "
          f"{Path(args.out).as_posix()}，再跑 demo 看坐标。")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
