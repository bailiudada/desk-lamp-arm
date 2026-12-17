"""OpenNI2 深度探针（Astra Pro 老款）。

用途：确认 OpenNI2.dll / 驱动 / 深度流 是否真的通了，并把内参、模式、帧统计打出来。

    cd host
    python tools/openni_probe.py
    python tools/openni_probe.py --dll-dir "C:\\Program Files\\Orbbec\\OpenNI2\\Redist"

输出直接贴给 S02，用来判断下一步走 ctypes 后端还是换采集方案。
"""
from __future__ import annotations

import argparse
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from lamp_host.vision.openni2 import OniCamera, find_dll  # noqa: E402


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description="OpenNI2 深度探针")
    ap.add_argument("--dll-dir", default=None,
                    help="OpenNI2.dll 所在目录（默认读 OPENNI2_REDIST 或常见安装路径）")
    ap.add_argument("--frames", type=int, default=10)
    args = ap.parse_args(argv)

    dll = find_dll(args.dll_dir)
    print(f"[dll] {dll or '未找到 OpenNI2.dll'}")
    if not dll:
        print("先装 Orbbec OpenNI SDK（Windows x64，含传感器驱动），或设置 OPENNI2_REDIST。")
        return 2

    cam = OniCamera(dll_dir=args.dll_dir)
    try:
        cam.open()
    except Exception as e:                       # 没驱动/没设备时把原因打全
        print(f"[open] 失败：{e}")
        return 3

    try:
        print(f"[version] OpenNI {cam.version()}")
        print(f"[device] {cam.device_name}  uri={cam.uri}")
        w, h, fps, pf = cam.mode
        print(f"[mode] {w}x{h}@{fps}  pixelFormat={pf}")

        import numpy as np
        depth, intr = cam.read()
        print(f"[intrinsics] fx={intr.fx:.2f} fy={intr.fy:.2f} "
              f"cx={intr.cx:.2f} cy={intr.cy:.2f}")

        vals = []
        for _ in range(max(1, args.frames)):
            depth, intr = cam.read()
            valid = depth[depth > 0]
            vals.append(depth.copy())
            if valid.size:
                print(f"  frame {len(vals):2d}: {depth.shape} 有效 {valid.size/depth.size*100:5.1f}% "
                      f"中位 {int(np.median(valid))}mm  范围 "
                      f"{int(valid.min())}-{int(valid.max())}mm")
            else:
                print(f"  frame {len(vals):2d}: 全 0（没收到红外/驱动未加载）")
        s = np.stack(vals)
        ok = s[s > 0]
        print(f"[summary] {len(vals)} 帧，有深度帧 {int((s.reshape(len(vals), -1) > 0).any(axis=1).sum())}，"
              f"有效像素中位 {int(np.median(ok)) if ok.size else 0}mm")
        if not ok.size:
            print("全 0：先跑 NiViewer 确认能看到深度；关掉其它占用相机的进程。")
    finally:
        cam.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
