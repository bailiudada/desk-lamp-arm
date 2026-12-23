"""S02 无标记自定位（方案1）重定位工具：摄像头挪动后自动恢复外参 T。

用法（host 目录下）::

    cd host
    python -X utf8 tools/map_relocalize.py            # 用 maps/latest 地图重定位并写回 calib/latest_T.json
    python -X utf8 tools/map_relocalize.py --dry-run  # 只看匹配/残差，不写标定文件
    python -X utf8 tools/map_relocalize.py --map desk1
    python -X utf8 tools/map_relocalize.py --map maps/desk1 --min-matches 15

流程：读地图（ORB 描述子 + 桌面系 3D 点）→ 抓一帧 UVC 彩色 → 2D↔3D 匹配 →
solvePnPRansac → 新的「相机 mm → 桌面 cm」外参 T → 写 ``calib/latest_T.json``
（旧文件备份为 ``latest_T.json.bak``），并保存匹配内点标注图 runs/reloc_frame.png。

失败时会打印原因（匹配点太少 / PnP 内点不足 / 残差过大），不会覆盖原标定。
环境变动太大时重新采集地图：``tools/map_capture.py``（建议建图后同机位先跑一次
本工具确认 T 一致）。
"""
from __future__ import annotations

import argparse
import json
import shutil
import sys
import time
from datetime import datetime
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))


def _resolve_map(arg: str | None, maps_dir: Path) -> Path | None:
    if not arg or arg == "latest":
        latest = maps_dir / "latest.json"
        if latest.exists():
            try:
                data = json.loads(latest.read_text(encoding="utf-8"))
            except Exception:
                data = {}
            name = data.get("name")
            if name:
                cand = maps_dir / str(name)
                if cand.exists():
                    return cand
            d = data.get("dir")
            if d and Path(d).exists():
                return Path(d)
        return None
    p = Path(arg)
    if p.exists():
        return p
    cand = maps_dir / arg
    if cand.exists():
        return cand
    return None


def _resolve_out(text: str) -> Path:
    p = Path(text)
    if p.is_absolute():
        return p
    return ROOT / p


def _write_T(out: Path, T, meta: dict, info: dict, map_dir: Path) -> Path:
    payload = {
        "frame": "desk",
        "unit_in": "mm",
        "unit_out": "cm",
        "desk_height_cm": float(meta.get("desk_height_cm", 12.0)),
        "T": [[round(float(x), 8) for x in row] for row in T],
        "source": "map_relocalize",
        "map": {"dir": str(map_dir), "name": meta.get("name")},
        "matches": int(info.get("matches", 0)),
        "inliers": int(info.get("inliers", 0)),
        "inlier_ratio": info.get("inlier_ratio"),
        "reproj_median_px": info.get("reproj_median_px"),
        "reproj_p95_px": info.get("reproj_p95_px"),
        "created": datetime.now().isoformat(timespec="seconds"),
        "note": "由桌面场景地图重定位得到；摄像头挪动后运行 tools/map_relocalize.py 更新",
    }
    out.parent.mkdir(parents=True, exist_ok=True)
    if out.exists():
        try:
            shutil.copy2(out, out.with_name(out.name + ".bak"))
        except OSError:
            pass
    tmp = out.with_name(out.name + ".tmp")
    tmp.write_text(json.dumps(payload, ensure_ascii=False, indent=2) + "\n",
                   encoding="utf-8")
    tmp.replace(out)
    return out


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--cfg", default=None, help="settings.yaml 路径")
    ap.add_argument("--map", default="latest",
                    help="地图名（maps/<name>）、地图目录或 latest（默认）")
    ap.add_argument("--maps-dir", default=str(ROOT / "maps"))
    ap.add_argument("--out", default=str(ROOT / "calib" / "latest_T.json"))
    ap.add_argument("--dry-run", action="store_true", help="只看结果，不写标定文件")
    ap.add_argument("--camera", default="astra", help="UVC 彩色相机：序号或名称片段")
    ap.add_argument("--width", type=int, default=640)
    ap.add_argument("--height", type=int, default=480)
    ap.add_argument("--fps", type=float, default=30.0)
    ap.add_argument("--min-matches", type=int, default=12)
    ap.add_argument("--min-inliers", type=int, default=10)
    ap.add_argument("--max-reproj-px", type=float, default=8.0,
                    help="重投影误差中位数上限（像素），超过就拒绝更新")
    ap.add_argument("--nfeatures", type=int, default=1200)
    ap.add_argument("--save-frame", default=str(ROOT / "runs" / "reloc_frame.png"))
    args = ap.parse_args(argv)

    try:
        import cv2
        import numpy as np
    except Exception as exc:                      # pragma: no cover - 环境问题
        print(f"[reloc] 需要 opencv + numpy：{exc}")
        return 2

    from lamp_host.config import settings
    from lamp_host.video.source import UvcSource
    from lamp_host.vision.relocalize import (color_intrinsics, load_map,
                                             relocalize)

    cfg = settings.load(args.cfg)
    vision = settings.get(cfg, "vision", {}) or {}
    dcfg = vision.get("depth", {}) or {}
    cfg_hfov = float(dcfg.get("color_hfov_deg", 80.9))
    cfg_vfov = float(dcfg.get("color_vfov_deg", 51.7))
    maps_dir = Path(args.maps_dir)
    if not maps_dir.is_absolute():
        maps_dir = ROOT / maps_dir
    map_dir = _resolve_map(args.map, maps_dir)
    if map_dir is None:
        print(f"[reloc] 找不到地图（--map {args.map}，maps 目录 {maps_dir}）")
        print("[reloc] 先采集建图：python -X utf8 tools/map_capture.py")
        return 2
    try:
        map_data, meta = load_map(map_dir)
    except Exception as exc:
        print(f"[reloc] 读地图失败 {map_dir}：{exc}")
        return 2
    if int(map_data["descriptors"].shape[0]) == 0:
        print(f"[reloc] 地图是空的：{map_dir}")
        return 2
    print(f"[reloc] 地图 {map_dir}：{int(map_data['descriptors'].shape[0])} 个特征点，"
          f"{meta.get('frames_captured', meta.get('frames', '?'))} 帧")

    image = None
    src = UvcSource(args.camera, width=args.width, height=args.height, fps=args.fps)
    src.open()
    print(f"[reloc] 等待彩色相机 {args.camera} 出帧...")
    t0 = time.time()
    while time.time() - t0 < 25.0:
        fr = src.read(timeout=0.5)
        if fr is not None:
            image = fr.image
            break
    src.close()
    if image is None:
        print("[reloc] 彩色相机 25 秒内没有出帧")
        return 2
    h, w = image.shape[:2]
    hfov = float(meta.get("color_hfov_deg") or cfg_hfov)
    vfov = float(meta.get("color_vfov_deg") or cfg_vfov)
    intr = None
    size = meta.get("color_size")
    if meta.get("color_intrinsics") and size and [int(size[0]), int(size[1])] == [w, h]:
        intr = tuple(float(v) for v in meta["color_intrinsics"])
    else:
        intr = color_intrinsics(w, h, hfov, vfov)
        print(f"[reloc] 当前帧尺寸 {w}x{h} 与地图 {size} 不一致，按视场角 {hfov}/{vfov} 重算内参")
    T, info = relocalize(map_data, image, intrinsics=intr,
                         hfov_deg=hfov, vfov_deg=vfov,
                         nfeatures=args.nfeatures,
                         min_matches=args.min_matches,
                         min_inliers=args.min_inliers, draw=True)
    print(f"[reloc] 匹配 {info.get('matches', 0)}，内点 {info.get('inliers', 0)}，"
          f"内点比例 {info.get('inlier_ratio')}，重投影中位 {info.get('reproj_median_px')}px "
          f"P95 {info.get('reproj_p95_px')}px")

    ann = image.copy()
    if info.get("ok"):
        for u, v in info.get("inlier_pixels") or []:
            cv2.circle(ann, (int(round(u)), int(round(v))), 3, (0, 255, 0), -1)
        text = f"reloc OK inliers={info.get('inliers')} reproj={info.get('reproj_median_px')}px"
    else:
        text = f"reloc FAILED: {info.get('reason')}"
    cv2.putText(ann, text[:110], (8, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.5,
                (0, 0, 0), 3, cv2.LINE_AA)
    cv2.putText(ann, text[:110], (8, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.5,
                (0, 255, 0) if info.get("ok") else (0, 0, 255), 1, cv2.LINE_AA)
    try:
        sp = Path(args.save_frame)
        sp.parent.mkdir(parents=True, exist_ok=True)
        try:
            ok, encoded = cv2.imencode(sp.suffix, ann)
            if not ok:
                raise OSError("image encoding failed")
            sp.write_bytes(encoded.tobytes())
        except (OSError, cv2.error) as exc:
            print(f"[reloc] cannot save diagnostic image {sp}: {exc}")
        print(f"[reloc] 标注图：{sp}")
    except Exception:
        pass

    if not info.get("ok"):
        print(f"[reloc] 重定位失败：{info.get('reason')}")
        print("[reloc] 未写标定文件；环境变化大就重新建图 tools/map_capture.py，"
              "或先用 A4 纸 tools/calib_T.py 重新标定")
        return 3
    med = info.get("reproj_median_px")
    if med is None or float(med) > float(args.max_reproj_px):
        print(f"[reloc] 重投影误差过大（{med}px > {args.max_reproj_px}px），拒绝更新")
        return 3
    if args.dry_run:
        print("[reloc] --dry-run：不写标定文件。T =")
        for row in T:
            print("  " + " ".join(f"{v:10.5f}" for v in row))
        return 0
    out = _resolve_out(args.out)
    _write_T(out, T, meta, info, map_dir)
    print(f"[reloc] 已更新外参：{out}（旧文件备份 *.bak）")
    print("[reloc] 现在运行 demo 会自动读取新的 T：python -X utf8 -m lamp_host.vision.demo --depth ...")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
