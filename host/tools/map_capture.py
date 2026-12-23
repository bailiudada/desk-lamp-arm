"""S02 无标记自定位（方案1）采集 + 建图工具。

用法（host 目录下）::

    cd host
    python -X utf8 tools/map_capture.py                  # 开窗口：自动抓帧(画面变化且间隔>=1s)，Q/B 结束并建图
    python -X utf8 tools/map_capture.py --name desk1      # 指定地图名（默认 desk_时间戳）
    python -X utf8 tools/map_capture.py --every 0.6 --max-frames 20
    python -X utf8 tools/map_capture.py --no-window       # 无头采集（按 --duration / --max-frames 结束）
    python -X utf8 tools/map_capture.py --build-only --name desk1   # 已有帧只重建地图
    python -X utf8 tools/map_capture.py --no-build --name desk1     # 只采帧，不建图

窗口按键：空格=手动抓一帧，A=开关自动抓帧，Q/B/ESC=结束（默认结束后自动建图）。
建图前提：``host/calib/latest_T.json`` 是当前有效的桌面系外参（先用 tools/calib_T.py
用 A4 纸标定一次；之后地图在摄像头挪动后仍可用来恢复 T）。

落盘：``host/maps/<name>/``
  * ``frames/NNNN.png`` + ``NNNN.npy``（彩色 BGR + uint16 深度 mm）
  * ``capture.json``（彩色尺寸/视场、深度内参、标定文件、帧列表）
  * ``map.npz`` + ``map_meta.json``（ORB 描述子 + 桌面系 3D 点，供 map_relocalize.py）
  * ``host/maps/latest.json`` 指向最近一次建好的地图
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


def _resolve_path(text: str) -> Path:
    p = Path(text)
    if p.is_absolute():
        return p
    cwd_p = Path.cwd() / p
    if cwd_p.exists():
        return cwd_p
    return ROOT / p


def _grab_depth(ds, timeout_s: float = 3.0):
    t0 = time.time()
    while time.time() - t0 < timeout_s:
        _, df = ds.read()
        if df is not None and getattr(df, "depth_mm", None) is not None:
            return df
    return None


def _read_capture(meta_path: Path) -> dict:
    if meta_path.exists():
        return json.loads(meta_path.read_text(encoding="utf-8"))
    return {}


def _load_frames(frames_dir: Path, meta: dict):
    """按 capture.json 读回帧；返回 build_map 需要的 frames 列表。"""
    import cv2
    import numpy as np
    from lamp_host.vision.depth import Intrinsics

    d = meta.get("depth_intrinsics") or {}
    intr = Intrinsics(fx=float(d.get("fx", 0.0)), fy=float(d.get("fy", 0.0)),
                      cx=float(d.get("cx", 0.0)), cy=float(d.get("cy", 0.0)),
                      width=int(d.get("width", 0)), height=int(d.get("height", 0)))
    hf = meta.get("color_hfov_deg")
    vf = meta.get("color_vfov_deg")
    frames = []
    items = meta.get("frames") or []
    if not items:
        items = [{"file": p.name} for p in sorted(frames_dir.glob("*.png"))]
    for it in items:
        name = it.get("file")
        if not name:
            continue
        png = frames_dir / name
        npy = png.with_suffix(".npy")
        if not png.exists() or not npy.exists():
            continue
        try:
            data = png.read_bytes()
            if not data:
                continue
            img = cv2.imdecode(np.frombuffer(data, dtype=np.uint8), cv2.IMREAD_COLOR)
            depth = np.load(npy)
        except (OSError, ValueError, cv2.error):
            continue
        if img is None or depth is None:
            continue
        frames.append({"image": img, "depth_mm": depth, "intr": intr,
                       "hfov_deg": hf, "vfov_deg": vf})
    return frames


def _build(name: str, map_dir: Path, calib_path: Path, args, cfg_hfov: float,
           cfg_vfov: float, desk_hcm: float) -> int:
    from lamp_host.vision.depth import Calib
    from lamp_host.vision.relocalize import (build_map, color_intrinsics,
                                             save_map)
    frames_dir = map_dir / "frames"
    meta = _read_capture(map_dir / "capture.json")
    frames = _load_frames(frames_dir, meta)
    if not frames:
        print(f"[map] {frames_dir} 下没有可用的帧")
        return 3
    calib = Calib.load(calib_path)
    calib_hcm = float(getattr(calib, "desk_height_cm", desk_hcm) or desk_hcm)
    if not meta.get("color_size"):
        h, w = frames[0]["image"].shape[:2]
        meta["color_size"] = [int(w), int(h)]
    w, h = (int(meta["color_size"][0]), int(meta["color_size"][1]))
    hfov = float(meta.get("color_hfov_deg") or cfg_hfov)
    vfov = float(meta.get("color_vfov_deg") or cfg_vfov)
    print(f"[map] 建图：{len(frames)} 帧，T 来自 {calib_path}")
    data = build_map(frames, calib.matrix, nfeatures=args.nfeatures,
                     min_mm=args.min_mm, max_mm=args.max_mm,
                     hfov_deg=hfov, vfov_deg=vfov, max_points=args.max_points)
    stats = data.get("stats") or {}
    if int(stats.get("keypoints", 0)) <= 0:
        print("[map] 建图失败：0 个有效特征点（检查标定 T、深度是否有效、"
              "画面是否太素/太近/深度全 0）")
        return 3
    out_meta = {
        "name": name,
        "created": datetime.now().isoformat(timespec="seconds"),
        "source": "map_capture",
        "calib_file": str(calib_path),
        "desk_height_cm": calib_hcm,
        "T_used": calib.matrix.tolist(),
        "color_size": [w, h],
        "color_hfov_deg": hfov,
        "color_vfov_deg": vfov,
        "color_intrinsics": list(color_intrinsics(w, h, hfov, vfov)),
        "depth_intrinsics": meta.get("depth_intrinsics"),
        "frames_captured": int(stats.get("frames", len(frames))),
    }
    save_map(map_dir, data, out_meta)
    latest = map_dir.parent / "latest.json"
    latest.write_text(json.dumps({
        "name": name, "dir": str(map_dir),
        "created": out_meta["created"],
        "keypoints": int(stats.get("keypoints", 0)),
        "frames": int(stats.get("frames", len(frames))),
    }, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(f"[map] 建图完成：{int(stats.get('keypoints', 0))} 个特征点，"
          f"{int(stats.get('frames', len(frames)))} 帧 → {map_dir}")
    print(f"[map] 地图：{map_dir / 'map.npz'}；索引：{latest}")
    print("[map] 之后摄像头挪了运行：python -X utf8 tools/map_relocalize.py")
    return 0


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--cfg", default=None, help="settings.yaml 路径")
    ap.add_argument("--name", default=None, help="地图名（默认 desk_时间戳）")
    ap.add_argument("--maps-dir", default=str(ROOT / "maps"))
    ap.add_argument("--calib", default=None,
                    help="初始外参 T 文件（默认 vision.depth.calib，即 calib/latest_T.json）")
    ap.add_argument("--camera", default="astra", help="UVC 彩色相机：序号或名称片段")
    ap.add_argument("--width", type=int, default=640)
    ap.add_argument("--height", type=int, default=480)
    ap.add_argument("--fps", type=float, default=30.0)
    ap.add_argument("--dll-dir", default=None,
                    help="OpenNI2.dll 所在目录（默认 vision.depth.openni2_dir / 环境变量）")
    ap.add_argument("--every", type=float, default=1.0,
                    help="自动抓帧的最小间隔（秒），默认 1.0")
    ap.add_argument("--min-change", type=float, default=5.0,
                    help="自动抓帧需要的最小画面变化（64x48 灰度平均绝对差），0=不看变化")
    ap.add_argument("--max-frames", type=int, default=12, help="最多抓多少帧（0=不限）")
    ap.add_argument("--duration", type=float, default=0.0,
                    help="运行时长上限（秒，0=不限；无窗口时常用）")
    ap.add_argument("--no-window", action="store_true", help="不开预览窗口（自动抓帧）")
    ap.add_argument("--no-build", action="store_true", help="只采帧不建图")
    ap.add_argument("--build-only", action="store_true", help="不采集，只用已有帧重建地图")
    ap.add_argument("--nfeatures", type=int, default=1200)
    ap.add_argument("--min-mm", type=float, default=300.0)
    ap.add_argument("--max-mm", type=float, default=6000.0)
    ap.add_argument("--max-points", type=int, default=40000)
    args = ap.parse_args(argv)

    try:
        import cv2
        import numpy as np
    except Exception as exc:                      # pragma: no cover - 环境问题
        print(f"[map] 需要 opencv + numpy：{exc}")
        return 2

    from lamp_host.config import settings
    from lamp_host.video.source import UvcSource
    from lamp_host.vision.depth import OpenNIDepthSource

    cfg = settings.load(args.cfg)
    vision = settings.get(cfg, "vision", {}) or {}
    dcfg = vision.get("depth", {}) or {}
    hfov = float(dcfg.get("color_hfov_deg", 80.9))
    vfov = float(dcfg.get("color_vfov_deg", 51.7))
    desk_hcm = float(settings.get(cfg, "world", {}).get("desk_height_cm", 12.0))
    calib_text = args.calib or str(dcfg.get("calib") or "calib/latest_T.json")
    calib_path = _resolve_path(calib_text)
    name = args.name or datetime.now().strftime("desk_%Y%m%d_%H%M%S")
    maps_dir = Path(args.maps_dir)
    if not maps_dir.is_absolute():
        maps_dir = ROOT / maps_dir
    map_dir = maps_dir / name
    frames_dir = map_dir / "frames"

    if args.build_only:
        if not (map_dir / "capture.json").exists():
            print(f"[map] {map_dir} 没有 capture.json，无法 --build-only")
            return 2
        return _build(name, map_dir, calib_path, args, hfov, vfov, desk_hcm)

    if not calib_path.exists():
        print(f"[map] 找不到初始标定 {calib_path}")
        print("[map] 先摆好 A4 纸标定一次：python -X utf8 tools/calib_T.py")
        print("[map] （地图建好后，之后摄像头挪动只需 tools/map_relocalize.py）")
        return 2

    frames_dir.mkdir(parents=True, exist_ok=True)
    meta = _read_capture(map_dir / "capture.json")
    frame_list = list(meta.get("frames") or [])
    idx = len(frame_list)
    for p in frames_dir.glob("*.png"):
        try:
            idx = max(idx, int(p.stem) + 1)
        except ValueError:
            pass

    src = UvcSource(args.camera, width=args.width, height=args.height,
                    fps=args.fps)
    ds = OpenNIDepthSource(dll_dir=args.dll_dir or dcfg.get("openni2_dir"))
    try:
        ds.open()
    except Exception as exc:
        print(f"[map] 深度相机打不开：{exc}")
        print("[map] 检查相机是否插好、OpenNI 驱动，或用 --dll-dir 指定 OpenNI2.dll 目录")
        return 2
    src.open()
    print(f"[map] 等待彩色相机 {args.camera} 出帧...")
    t0 = time.time()
    first = None
    while time.time() - t0 < 25.0:
        first = src.read(timeout=0.5)
        if first is not None:
            break
    if first is None:
        print("[map] 彩色相机 25 秒内没有出帧，退出")
        src.close()
        ds.close()
        return 2
    print("[map] 摄像头就绪。")
    if not args.no_window:
        print("[map] 窗口按键：空格=手动抓帧，A=自动抓帧开关，Q/B/ESC=结束并建图")

    win = "map_capture"
    if not args.no_window:
        cv2.namedWindow(win, cv2.WINDOW_NORMAL)

    auto = True
    last_shot = 0.0
    last_small = None
    shot_flash = 0.0
    started = time.time()
    total_this_run = 0
    code = 0
    try:
        while True:
            now = time.time()
            if args.duration > 0 and now - started >= args.duration:
                break
            fr = src.read(timeout=0.5)
            if fr is None:
                if args.no_window and now - started > 5.0 and total_this_run == 0:
                    print("[map] 等不到彩色帧")
                    code = 2
                    break
                continue
            image = fr.image
            small = cv2.resize(cv2.cvtColor(image, cv2.COLOR_BGR2GRAY), (64, 48))
            small = small.astype(np.float32)
            change = None
            if last_small is not None:
                change = float(np.mean(np.abs(small - last_small)))
            key = -1
            if not args.no_window:
                vis = image.copy()
                h, w = vis.shape[:2]
                lines = [
                    f"MAP CAPTURE name={name}",
                    f"frames={idx} auto={'ON' if auto else 'OFF'} every={args.every:.1f}s",
                    "SPACE=shot  A=auto  Q/B=finish+build",
                ]
                if change is not None:
                    lines.append(f"change={change:.1f} (min {args.min_change:.1f})")
                if time.time() - shot_flash < 0.35:
                    lines.append("** CAPTURED **")
                y = 22
                for text in lines:
                    cv2.putText(vis, text, (10, y), cv2.FONT_HERSHEY_SIMPLEX,
                                0.55, (0, 0, 0), 3, cv2.LINE_AA)
                    cv2.putText(vis, text, (10, y), cv2.FONT_HERSHEY_SIMPLEX,
                                0.55, (0, 255, 0), 1, cv2.LINE_AA)
                    y += 24
                cv2.imshow(win, vis)
                key = cv2.waitKey(1) & 0xFF
                try:
                    if cv2.getWindowProperty(win, cv2.WND_PROP_VISIBLE) < 1:
                        break
                except cv2.error:
                    break
            if key in (27, ord("q"), ord("Q"), ord("b"), ord("B")):
                break
            if key == ord("a") or key == ord("A"):
                auto = not auto
                print(f"[map] 自动抓帧：{'开' if auto else '关'}")
                continue
            manual = key == 32
            due = auto and (now - last_shot >= args.every) and (
                last_small is None or change is None or change >= args.min_change)
            if not (manual or due):
                continue
            if args.max_frames and idx >= args.max_frames:
                print(f"[map] 已到 --max-frames={args.max_frames}，结束采集")
                break
            df = _grab_depth(ds, timeout_s=3.0)
            if df is None:
                print("[map] 深度帧读取超时，跳过这次抓帧")
                continue
            name_png = f"{idx:04d}.png"
            try:
                ok, encoded = cv2.imencode(".png", image)
                if not ok:
                    raise OSError("PNG encoding failed")
                (frames_dir / name_png).write_bytes(encoded.tobytes())
                np.save(frames_dir / Path(name_png).with_suffix(".npy"), df.depth_mm)
            except (OSError, cv2.error) as exc:
                print(f"[map] cannot save frame {name_png}: {exc}")
                code = 4
                break
            frame_list.append({"file": name_png, "ts": round(time.time(), 3),
                               "change": None if change is None else round(change, 2)})
            idx += 1
            total_this_run += 1
            last_small = small
            last_shot = now
            shot_flash = now
            if not meta.get("depth_intrinsics"):
                intr = getattr(df, "intr", None)
                if intr is not None and hasattr(intr, "to_dict"):
                    meta["depth_intrinsics"] = intr.to_dict()
            print(f"[map] 抓帧 {name_png}（第 {total_this_run} 帧，变化 {change if change is None else round(change, 1)}）")
    except KeyboardInterrupt:
        print("\n[map] 收到 Ctrl+C，结束采集并建图")
    finally:
        if not args.no_window:
            try:
                cv2.destroyAllWindows()
            except cv2.error:
                pass
        src.close()
        ds.close()

    if total_this_run == 0 and not frame_list:
        print("[map] 没有抓到任何帧")
        return code or 3
    out_meta = {
        "name": name,
        "created": datetime.now().isoformat(timespec="seconds"),
        "camera": args.camera,
        "color_size": [int(image.shape[1]), int(image.shape[0])],
        "color_hfov_deg": hfov,
        "color_vfov_deg": vfov,
        "depth_intrinsics": meta.get("depth_intrinsics"),
        "calib_file": str(calib_path),
        "frames": frame_list,
    }
    (map_dir / "capture.json").write_text(
        json.dumps(out_meta, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(f"[map] 共 {idx} 帧，已保存 {map_dir / 'capture.json'}")
    if args.no_build:
        print(f"[map] 之后可重建：python -X utf8 tools/map_capture.py --build-only --name {name}")
        return code
    return _build(name, map_dir, calib_path, args, hfov, vfov, desk_hcm)


if __name__ == "__main__":
    raise SystemExit(main())
