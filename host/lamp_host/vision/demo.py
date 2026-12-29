"""S02 视觉 demo：PC 摄像头 + YOLO 检测 + 骨架 + 驼背，实时输出 JSON。

没有双目/深度相机也能跑，先用它把「环境配置、模型调用、骨架识别」跑通：

    cd host
    python -m lamp_host.vision.demo                 # 默认摄像头 0，开窗口
    python -m lamp_host.vision.demo --camera 1      # 第二个摄像头
    python -m lamp_host.vision.demo --no-window --print-every 1 \
        --jsonl runs/vision.jsonl                   # 无头跑，落盘给上下文/回放
    python -m lamp_host.vision.demo --state runs/state.json
                                                    # 每秒整份覆盖 runs/state.json

看完直接按 ``q`` / ``Esc``。窗口里：

* 绿框 = 检测到的物品（框上方是 id/名称/置信度，框下方是 (x, y, z) cm 坐标；无深度时显示原因）；
* 红框 = 人；骨架按 COCO-17 画，只画置信度够的点；
* 手机 ArUco 标定生成本轮外参，结合深度计算物品在灯座桌面系的位置。

JSON 契约见 ``vision/engine.py`` 的模块文档；每一帧都打印会刷屏，默认 1 秒打一条。
"""
from __future__ import annotations

import argparse
import json
import time
from pathlib import Path

from ..config import settings
from ..video.source import UvcSource
from .engine import VisionEngine
from .statefile import write_bytes, write_state
from .aiview import to_ai_snapshot

# COCO-17 骨架连线（0 鼻, 1/2 眼, 3/4 耳, 5/6 肩, 7/8 肘, 9/10 腕,
# 11/12 髋, 13/14 膝, 15/16 踝）
SKELETON = [
    (0, 1), (0, 2), (1, 3), (2, 4),
    (5, 6), (5, 7), (7, 9), (6, 8), (8, 10),
    (5, 11), (6, 12), (11, 12),
    (11, 13), (13, 15), (12, 14), (14, 16),
]


def draw(frame, payload: dict, fps: float, frame_label: str = "") -> None:
    """把检测框/骨架画到帧上（就地修改），并标注各物品的桌面系坐标。"""
    import cv2

    for d in payload.get("detections") or []:
        box = d.get("box")
        if not box:
            continue
        x1, y1, x2, y2 = box
        cv2.rectangle(frame, (x1, y1), (x2, y2), (0, 200, 0), 2)
        label = f'#{d.get("id", "?")} {d["name"]} {d["conf"]:.2f}'
        cv2.putText(frame, label, (x1, max(14, y1 - 6)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 200, 0), 1, cv2.LINE_AA)
        x, y, z = d.get("x"), d.get("y"), d.get("z")
        pos_color = (0, 220, 255)
        if d.get("valid") and x is not None:
            pos = f'({x:.1f}, {y:.1f}, {z:.1f})cm'
            if "stable" in d:
                if d.get("stable"):
                    pos += f' [stable {d.get("n_samples", "?")}f]'
                    pos_color = (0, 255, 0)
                else:
                    pos += f' [wait {d.get("n_samples", 0)}f]'
        else:
            pos = f'-- {d.get("reason") or "no_pos"}'
        cv2.putText(frame, pos, (x1, min(frame.shape[0] - 4, y2 + 16)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.48, pos_color, 1, cv2.LINE_AA)

    pose = payload.get("pose")
    if pose:
        kpts = pose.get("landmarks") or []
        for a, b in SKELETON:
            if a >= len(kpts) or b >= len(kpts):
                continue
            if kpts[a][2] < 0.3 or kpts[b][2] < 0.3:
                continue
            cv2.line(frame, (int(kpts[a][0]), int(kpts[a][1])),
                     (int(kpts[b][0]), int(kpts[b][1])), (0, 165, 255), 2)
        for x, y, v in kpts:
            if v >= 0.3:
                cv2.circle(frame, (int(x), int(y)), 3, (0, 0, 255), -1)
        pb = pose.get("box")
        if pb:
            cv2.rectangle(frame, (pb[0], pb[1]), (pb[2], pb[3]), (0, 0, 255), 1)

        angle = pose.get("angle")
        status = pose.get("status") or "unknown"
        color = (0, 0, 255) if status == "hunch" else (0, 200, 0)
        text = f'angle={angle if angle is not None else "--"}  {status}'
        cv2.putText(frame, text, (10, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.7,
                    color, 2, cv2.LINE_AA)
        if pose.get("alert"):
            cv2.putText(frame, "HUNCH!", (10, 56), cv2.FONT_HERSHEY_SIMPLEX, 0.9,
                        (0, 0, 255), 2, cv2.LINE_AA)

    cv2.putText(frame, f"{fps:4.1f} fps", (frame.shape[1] - 110, 24),
                cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 0), 1, cv2.LINE_AA)
    if frame_label:
        cv2.putText(frame, frame_label, (10, frame.shape[0] - 10),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.48, (0, 220, 255), 1, cv2.LINE_AA)


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description="S02 视觉 demo（UVC 摄像头 + YOLO）")
    ap.add_argument("--cfg", default=None, help="settings.yaml 路径")
    ap.add_argument("--camera", default="astra",
                    help="摄像头序号（0/1）、设备名片段（如 astra/auto）或 OpenCV 字符串；插拔后序号会变，默认按名字找 Astra")
    ap.add_argument("--width", type=int, default=0)
    ap.add_argument("--height", type=int, default=0)
    ap.add_argument("--fps", type=float, default=30.0)
    ap.add_argument("--model", default=None, help="检测权重，默认取 settings")
    ap.add_argument("--pose-model", default=None, help="骨架权重，默认取 settings")
    ap.add_argument("--conf", type=float, default=None)
    ap.add_argument("--device", default=None, help="cpu / 0 / auto")
    ap.add_argument("--print-every", type=float, default=1.0,
                    help="每隔几秒打一条 JSON（0 = 不打）")
    ap.add_argument("--jsonl", default=None, help="把每帧 JSON 追加写到这个文件")
    ap.add_argument("--state", default=None,
                    help="定期整份覆盖写这个 JSON 文件（给其他进程轮询最新状态）")
    ap.add_argument("--ready-file", help="首次写出已标定的深度帧后通知启动器")
    ap.add_argument("--state-every", type=float, default=0.15,
                    help="--state 的覆盖间隔（秒）")
    ap.add_argument("--ai-state", default=None,
                    help="给大模型看的最新场景快照（scene_v1）每 --ai-every 秒覆盖写")
    ap.add_argument("--ai-jsonl", default=None,
                    help="把 scene_v1 快照追加写 JSONL（历史，喂线上 AI）")
    ap.add_argument("--ai-every", type=float, default=2.0,
                    help="--ai-state/--ai-jsonl 的写入间隔（秒，默认 2）")
    ap.add_argument("--overlay-url", default=None,
                    help="把结果推到面板，如 http://127.0.0.1:8080")
    ap.add_argument("--video-out", default=None,
                    help="把最新彩色帧写成 JPEG 文件（如 runs/frame.jpg），供面板 MJPEG 直播")
    ap.add_argument("--video-fps", type=float, default=10.0,
                    help="--video-out 的帧率上限（默认 10）")
    ap.add_argument("--video-quality", type=int, default=75,
                    help="--video-out 的 JPEG 质量（默认 75）")
    ap.add_argument("--duration", type=float, default=0.0, help="跑几秒后退出（0=一直跑）")
    ap.add_argument("--no-window", action="store_true", help="无头模式（服务器/CI）")
    ap.add_argument("--depth", action="store_true", default=None,
                    help="启用 OpenNI2 深度（默认跟随 settings vision.depth.enabled）")
    ap.add_argument("--no-depth", action="store_true", help="禁用深度（即使 settings 开了）")
    ap.add_argument("--dll-dir", default=None,
                    help="OpenNI2.dll 所在目录（覆盖 settings vision.depth.openni2_dir）")
    ap.add_argument("--calib", default=None,
                    help="4×4 外参 T 文件（覆盖 settings vision.depth.calib）")
    a = ap.parse_args(argv)

    cfg = settings.load(a.cfg)
    v = dict(settings.get(cfg, "vision", {}) or {})
    cb = dict(settings.get(cfg, "calibration", {}) or {})
    off = cb.get("paper_offset_cm", [0.0, 0.0]) or [0.0, 0.0]
    off_x, off_y = float(off[0]), float(off[1])
    if abs(off_x) < 1e-9 and abs(off_y) < 1e-9:
        frame_label = "paper frame (= desk frame, xy offset 0)"
    else:
        frame_label = f"lamp desk frame (paper offset x={off_x:g} y={off_y:g} cm)"
    dcfg = dict(v.get("depth", {}) or {})
    if a.dll_dir:
        dcfg["openni2_dir"] = a.dll_dir
    if a.calib:
        dcfg["calib"] = a.calib
    if a.depth:
        dcfg["enabled"] = True
    if a.no_depth:
        dcfg["enabled"] = False
    v["depth"] = dcfg
    if a.model:
        v["detector"] = a.model
    if a.pose_model:
        v["pose_model"] = a.pose_model
    if a.conf is not None:
        v["conf"] = a.conf
    if a.device:
        v["device"] = a.device

    cam_w = a.width or 640
    cam_h = a.height or 480
    src = UvcSource(a.camera, width=cam_w, height=cam_h, fps=a.fps)
    src.open()
    first = src.read(timeout=25.0)  # DSHOW 冷启动+MJPG 重协商可达十几秒
    if first is None:
        print(f"[vision] 打不开摄像头 {a.camera!r}。"
              "检查占用、换 --camera 1，或用 Windows 相机 App 试一眼。")
        return 2

    engine = VisionEngine({**cfg, "vision": v})

    # 深度（OpenNI2，彩色走 UVC；未做 D2C，彩色框按 FOV 近似映射到深度像素）
    depth_src = None
    if bool(dcfg.get("enabled", False)):
        from .depth import OpenNIDepthSource
        try:
            depth_src = OpenNIDepthSource(dll_dir=dcfg.get("openni2_dir"))
            depth_src.open()
            print("[vision] 深度 OpenNI2 已打开（未做 D2C，彩色→深度用 FOV 近似对齐）")
        except Exception as exc:
            print(f"[vision] 深度打开失败：{exc}；本次退回无深度近似坐标")
            depth_src = None
    if depth_src is None and a.ready_file:
        src.close()
        print("[vision] 本轮要求已标定深度，未能打开深度设备。")
        return 2
    if depth_src is None:
        print("[vision] 未启用深度：坐标为 pixel_to_desk 近似（mode=approx，z=0）")
    out_path = Path(a.jsonl) if a.jsonl else None
    if out_path:
        out_path.parent.mkdir(parents=True, exist_ok=True)
        print(f"[vision] JSON 追加写到 {out_path}")
    state_path = Path(a.state) if a.state else None
    if state_path:
        state_path.parent.mkdir(parents=True, exist_ok=True)
        cadence = f"每 {a.state_every:g} 秒" if a.state_every > 0 else "每个推理帧"
        print(f"[vision] 最新状态{cadence}覆盖写到 {state_path}")
    video_path = Path(a.video_out) if a.video_out else None
    if video_path:
        video_path.parent.mkdir(parents=True, exist_ok=True)
        print(f"[vision] 实时画面每 {a.video_fps:g} fps 写到 {video_path}（供面板直播）")
    ai_state = Path(a.ai_state) if a.ai_state else None
    ai_log = Path(a.ai_jsonl) if a.ai_jsonl else None
    for _p in (ai_state, ai_log):
        if _p:
            _p.parent.mkdir(parents=True, exist_ok=True)
    if ai_state:
        print(f"[vision] AI 场景快照每 {a.ai_every:g} 秒覆盖写到 {ai_state}")
    if ai_log:
        print(f"[vision] AI 场景快照每 {a.ai_every:g} 秒追加写到 {ai_log}")

    print(f"[vision] 摄像头 {a.camera} 已打开 {first.image.shape[1]}x{first.image.shape[0]}，"
          f"模型 {v.get('detector', 'yolo11n.pt')} / {v.get('pose_model', 'yolo11n-pose.pt')}，"
          f"坐标标注：{frame_label}，Ctrl+C 或 q 退出")

    start = time.monotonic()
    last_print = 0.0
    last_overlay = 0.0
    last_video = 0.0
    last_video_err = -1e9
    video_interval = 1.0 / max(1.0, float(a.video_fps or 10.0))
    last_state = 0.0
    last_state_err = -1e9
    retry_depth_at = 0.0
    last_ai = 0.0
    fps = 0.0
    n = 0
    try:
        with (open(out_path, "a", encoding="utf-8") if out_path else _NullCtx()) as fh, \
                (open(ai_log, "a", encoding="utf-8") if ai_log else _NullCtx()) as fh_ai:
            while True:
                t0 = time.monotonic()
                if a.duration and t0 - start >= a.duration:
                    break
                fr = src.read(timeout=1.0)
                if fr is None:
                    empty = engine.process(None)
                    if state_path:
                        try:
                            write_state(state_path, empty)
                        except OSError:
                            pass
                    time.sleep(0.01)
                    continue

                df = None
                if depth_src is not None and t0 >= retry_depth_at:
                    try:
                        _, df = depth_src.read()
                    except Exception as exc:
                        print(f"[vision] 读深度失败：{exc}，暂停照射并在 1 秒后重试")
                        retry_depth_at = time.monotonic() + 1.0
                payload = engine.process(fr.image, depth=df)
                n += 1
                dt = time.monotonic() - t0
                fps = 0.9 * fps + 0.1 * (1.0 / dt) if n > 1 else 1.0 / max(dt, 1e-6)

                if out_path:
                    fh.write(json.dumps(payload, ensure_ascii=False) + "\n")
                if state_path and time.monotonic() - last_state >= a.state_every:
                    last_state = time.monotonic()
                    try:
                        write_state(state_path, payload, indent=2)
                        if a.ready_file and df is not None and engine._calibration() is not None:
                            # 启动器收到信号会移走临时标定文件，本进程固定使用本轮已加载的外参。
                            engine.calib_file = ""
                            Path(a.ready_file).touch()
                            a.ready_file = None
                    except OSError as exc:   # 被别的程序短暂占用/锁住：下个周期继续重试，别永久停写
                        now = time.monotonic()
                        if now - last_state_err >= 10.0:
                            print(f"[vision] 写 {state_path} 失败：{exc}（稍后重试）")
                            last_state_err = now
                if video_path and time.monotonic() - last_video >= video_interval:
                    last_video = time.monotonic()
                    try:
                        import cv2 as _cv2
                        ok, buf = _cv2.imencode(
                            ".jpg", fr.image,
                            [int(_cv2.IMWRITE_JPEG_QUALITY),
                             max(30, min(95, int(a.video_quality)))])
                        if ok:
                            write_bytes(video_path, buf.tobytes())
                    except OSError as exc:
                        now = time.monotonic()
                        if now - last_video_err >= 10.0:
                            print(f"[vision] 写 {video_path} 失败：{exc}（稍后重试）")
                            last_video_err = now
                if (ai_state or ai_log) and time.monotonic() - last_ai >= a.ai_every:
                    last_ai = time.monotonic()
                    snap = to_ai_snapshot(payload)
                    if ai_log:
                        fh_ai.write(json.dumps(snap, ensure_ascii=False) + "\n")
                        fh_ai.flush()
                    if ai_state:
                        try:
                            write_state(ai_state, snap, indent=2)
                        except OSError as exc:
                            print(f"[vision] 写 {ai_state} 失败：{exc}，后续不再尝试")
                            ai_state = None
                if a.overlay_url and time.monotonic() - last_overlay >= 0.1:
                    last_overlay = time.monotonic()
                    _post_overlay(a.overlay_url, payload)
                if a.print_every > 0 and time.monotonic() - last_print >= a.print_every:
                    last_print = time.monotonic()
                    print(json.dumps(payload, ensure_ascii=False), flush=True)

                if not a.no_window:
                    import cv2
                    draw(fr.image, payload, fps, frame_label)
                    cv2.imshow("S02 vision - q/ESC quit", fr.image)
                    key = cv2.waitKey(1) & 0xFF
                    if key in (ord("q"), 27):
                        break
    except KeyboardInterrupt:
        pass
    finally:
        src.close()
        if depth_src is not None:
            try:
                depth_src.close()
            except Exception:
                pass
        engine.close()
        if not a.no_window:
            try:
                import cv2
                cv2.destroyAllWindows()
            except Exception:
                pass
    print(f"[vision] 已处理 {n} 帧")
    return 0


class _NullCtx:
    def __enter__(self):
        return None

    def __exit__(self, *exc):
        return False


def _post_overlay(url: str, payload: dict, timeout: float = 0.5) -> bool:
    """把一帧结果推给面板 ``POST /api/overlay``（失败静默，不影响本地 demo）。"""
    import urllib.error
    import urllib.request
    body = json.dumps(payload, ensure_ascii=False).encode("utf-8")
    req = urllib.request.Request(
        url.rstrip("/") + "/api/overlay", data=body,
        headers={"Content-Type": "application/json"}, method="POST")
    try:
        with urllib.request.urlopen(req, timeout=timeout) as resp:
            return 200 <= resp.status < 300
    except (urllib.error.URLError, TimeoutError, OSError):
        return False


if __name__ == "__main__":
    raise SystemExit(main())
