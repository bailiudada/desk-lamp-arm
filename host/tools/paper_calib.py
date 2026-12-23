"""A4 纸面标定：在摄像头画面里点 4 个纸角，生成纸面坐标系。

用法（默认摄像头按名选 astra，640×480）::

    cd host
    python tools/paper_calib.py                         # 开窗口点 4 个角
    python tools/paper_calib.py --corners "330,180;610,200;600,420;320,400"

点击顺序（沿纸边绕一圈，不能交叉）::

    P0（x 负、y 负） → 沿长边 → P1（x 正方向）
    → 沿短边 → P2（x 正、y 正） → P3 → 回到 P0

坐标系：原点 = 纸中心，x 轴 = 长边 P0→P1，y 轴 = 短边 P0→P3，单位 cm。
保存到 ``host/calib/paper_a4.json``，之后 ``tools/paper_phone.py`` 会读它。
相机挪动过要重标；纸上东西没变但相机没动就不用重标。
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import cv2

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from lamp_host.video.source import UvcSource
from lamp_host.vision.paper import CORNER_TIPS, PaperCalibration


def parse_corners(text: str) -> list[tuple[float, float]]:
    pts = []
    for part in text.replace(";", " ").split():
        u, v = part.split(",")
        pts.append((float(u), float(v)))
    if len(pts) != 4:
        raise ValueError("--corners 需要 4 个 x,y，如 \"330,180;610,200;600,420;320,400\"")
    return pts


def grab_frame(camera, image: str | None, width: int, height: int):
    if image:
        img = cv2.imread(image)
        if img is None:
            raise RuntimeError(f"读不到图片：{image}")
        return img
    src = UvcSource(camera, width=width, height=height, fps=30.0)
    src.open()
    try:
        fr = src.read(timeout=25.0)
    finally:
        src.close()
    if fr is None:
        raise RuntimeError(f"UVC 相机 {camera!r} 取不到帧（被占用或驱动异常）")
    return fr.image


def interactive(frame) -> list[tuple[float, float]]:
    clicks: list[tuple[float, float]] = []
    win = "A4 paper calibration - click P0 P1 P2 P3 (r=reset, q/esc=quit)"

    def redraw():
        vis = frame.copy()
        for i, (u, v) in enumerate(clicks):
            cv2.circle(vis, (int(u), int(v)), 6, (0, 0, 255), -1)
            cv2.putText(vis, f"P{i}", (int(u) + 8, int(v) - 8),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2)
            if i > 0:
                cv2.line(vis, (int(clicks[i - 1][0]), int(clicks[i - 1][1])),
                         (int(u), int(v)), (0, 255, 255), 2)
        if len(clicks) == 4:
            cv2.line(vis, (int(clicks[3][0]), int(clicks[3][1])),
                     (int(clicks[0][0]), int(clicks[0][1])), (0, 255, 255), 2)
        for i, tip in enumerate(CORNER_TIPS):
            if i == len(clicks):
                cv2.putText(vis, tip.split("：")[0] + " next", (10, 24 + 0),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
                break
        cv2.imshow(win, vis)

    def on_mouse(event, x, y, flags, param):
        if event == cv2.EVENT_LBUTTONDOWN and len(clicks) < 4:
            clicks.append((float(x), float(y)))
            redraw()

    cv2.namedWindow(win)
    cv2.setMouseCallback(win, on_mouse)
    for i, tip in enumerate(CORNER_TIPS):
        print(f"  第 {i + 1} 个角 {tip}")
    redraw()
    while True:
        key = cv2.waitKey(30) & 0xFF
        if key in (ord("q"), 27):
            clicks = []
            break
        if key == ord("r"):
            clicks.clear()
            redraw()
        if len(clicks) == 4:
            # 停一下让用户看到最后一个点，再等回车/空格确认，r 重来
            cv2.putText(frame, "Enter=save  r=reset", (10, frame.shape[0] - 16),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
            redraw()
            k2 = cv2.waitKey(0) & 0xFF
            if k2 in (13, 10, 32):
                break
            if k2 == ord("r"):
                clicks.clear()
            if k2 in (ord("q"), 27):
                clicks = []
                break
    cv2.destroyAllWindows()
    return clicks


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--camera", default="astra",
                    help="UVC 彩色相机：序号 / 设备名片段（默认 astra）")
    ap.add_argument("--width", type=int, default=640)
    ap.add_argument("--height", type=int, default=480)
    ap.add_argument("--image", default=None, help="不取相机，直接用这张图片标定")
    ap.add_argument("--corners", default=None,
                    help="不点击，直接给 4 个像素角点：\"u0,v0;u1,v1;u2,v2;u3,v3\"")
    ap.add_argument("--out", default=str(ROOT / "calib" / "paper_a4.json"))
    ap.add_argument("--auto", action="store_true",
                    help="自动识别 A4 纸四角，不用点击（纸需整张在画面内）")
    ap.add_argument("--debug", action="store_true", help="--auto 时打印候选信息")
    args = ap.parse_args()

    if args.corners:
        corners = parse_corners(args.corners)
    else:
        frame = grab_frame(args.camera, args.image, args.width, args.height)
        if args.auto:
            from lamp_host.vision.paper_detect import detect_a4
            corners = detect_a4(frame, debug=args.debug)
            if corners is None:
                dbg = ROOT / "runs" / "paper_auto_fail.png"
                dbg.parent.mkdir(parents=True, exist_ok=True)
                cv2.imwrite(str(dbg), frame)
                print(f"[失败] 自动识别 A4 纸失败；已保存现场画面：{dbg}")
                print("       纸要整张在画面里、四周留边、不要太斜；或用不带 --auto 的方式手动点 4 个角")
                return 1
            print(f"[auto] 识别到 A4 纸四角：{corners}")
        else:
            corners = interactive(frame)
            if len(corners) != 4:
                print("[取消] 没有点满 4 个角，未保存")
                return 1
    try:
        calib = PaperCalibration(corners)
    except ValueError as e:
        print(f"[失败] {e}")
        return 1
    out = calib.save(args.out)
    print(json.dumps(calib.to_dict(), ensure_ascii=False, indent=2))
    print(f"[OK] 已保存纸面标定：{out}")
    print("提示：x 轴 = 长边 P0→P1，y 轴 = 短边 P0→P3，原点 = 纸中心，单位 cm")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
