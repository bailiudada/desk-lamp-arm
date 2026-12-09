"""往面板投递模拟的检测框 + 17 点骨架，用来在没有 S02 / 摄像头时验收界面。

**它不产生真实视觉结果**，只是把 ``POST /api/overlay`` 的格式跑通。S02 的正式实现
应该在自己的检测循环里直接调 ``hub.set_overlay()``（同进程）或 POST 同样的 JSON。

用法::

    python -m lamp_host.panel.demo_feed --url http://127.0.0.1:8080

坐标约定：``frame`` 写 960×540，``box`` / ``landmarks`` 都按这个参考帧给像素；
面板会按实际视频尺寸自动缩放（视频是 640×360 也能对齐）。
"""
from __future__ import annotations

import argparse
import json
import math
import time
import urllib.error
import urllib.request

# COCO-17 关键点，一个坐在桌前的人（右侧）。坐标按 960×540 参考帧。
_BASE_POINTS = [
    (650, 118),   # 0 鼻
    (638, 110),   # 1 左眼
    (662, 110),   # 2 右眼
    (624, 116),   # 3 左耳
    (676, 116),   # 4 右耳
    (596, 210),   # 5 左肩
    (704, 210),   # 6 右肩
    (570, 300),   # 7 左肘
    (730, 300),   # 8 右肘
    (560, 378),   # 9 左腕
    (740, 378),   # 10 右腕
    (612, 382),   # 11 左髋
    (688, 382),   # 12 右髋
    (604, 468),   # 13 左膝
    (696, 468),   # 14 右膝
    (598, 528),   # 15 左踝
    (702, 528),   # 16 右踝
]


def _payload(t: float) -> dict:
    # 姿态角在 16°~36° 之间缓慢摆动，会跨过 25° 的驼背阈值
    angle = 26.0 + 10.0 * math.sin(t / 7.0)
    hunched = angle >= 25.0
    bob = math.sin(t / 3.0) * 2.0
    points = []
    for i, (x, y) in enumerate(_BASE_POINTS):
        vis = 0.35 if i in (15, 16) else 0.95   # 脚踝常被桌子挡住
        points.append([x, y + bob, vis])

    drift = math.sin(t / 2.2) * 5.0
    detections = [
        {"name": "杯子", "conf": 0.91,
         "box": [176 + drift, 318, 252 + drift, 396],
         "x": 21.4, "y": 7.8, "z": 6.5},
        {"name": "键盘", "conf": 0.86,
         "box": [300, 408, 610, 474],
         "x": 14.2, "y": -1.5, "z": 1.5},
        {"name": "笔记本", "conf": 0.78,
         "box": [716, 336, 846, 418],
         "x": 24.0, "y": -12.0, "z": 2.0},
    ]
    return {
        "source": "demo_feed",
        "frame": {"width": 960, "height": 540},
        "detections": detections,
        "pose": {"landmarks": points, "angle": round(angle, 1),
                 "status": "hunch" if hunched else "upright"},
    }


def _post(url: str, payload: dict, timeout: float = 1.5) -> bool:
    body = json.dumps(payload, ensure_ascii=False).encode("utf-8")
    req = urllib.request.Request(url.rstrip("/") + "/api/overlay", data=body,
                                 headers={"Content-Type": "application/json"},
                                 method="POST")
    try:
        with urllib.request.urlopen(req, timeout=timeout) as resp:
            return 200 <= resp.status < 300
    except (urllib.error.URLError, TimeoutError, OSError):
        return False


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description="面板叠加数据模拟器（非真实视觉）")
    ap.add_argument("--url", default="http://127.0.0.1:8080")
    ap.add_argument("--fps", type=float, default=8.0)
    ap.add_argument("--duration", type=float, default=0.0, help="0 = 一直跑")
    a = ap.parse_args(argv)

    interval = 1.0 / max(1.0, a.fps)
    start = time.monotonic()
    n = 0
    fail = 0
    print(f"[demo] 向 {a.url}/api/overlay 投递模拟检测框/骨架，Ctrl+C 退出")
    try:
        while True:
            t = time.monotonic() - start
            if a.duration and t > a.duration:
                break
            if _post(a.url, _payload(t)):
                n += 1
                fail = 0
            else:
                fail += 1
                if fail in (1, 20, 100):
                    print("[demo] 面板还没起来？稍后自动重试…")
            time.sleep(interval)
    except KeyboardInterrupt:
        pass
    print(f"[demo] 已发送 {n} 帧叠加数据")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
