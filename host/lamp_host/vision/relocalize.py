"""S02 无标记自定位（方案1）：桌面场景 RGB-D 建图 + 重定位出外参 T。

背景：灯座被毛绒完全罩住，不能贴标定板；摄像头挪动后希望程序自己恢复
「相机 → 桌面系」的固定 4×4 外参 ``T``。做法是**不依赖灯座上的标志物**，
把一次性标定过的整个桌面场景当作地图：

1. 用当前有效的 ``Calib.matrix`` 采集若干张彩色+深度帧（tools/map_capture.py），
   对每帧提 ORB 特征，按深度反投影到相机系，再换算到桌面系（world，cm，
   z 含 h），存成「描述子 + 桌面系 3D 点」地图（maps/<name>/map.npz）；
2. 摄像头之后被挪动：当前彩色帧提 ORB，和地图描述子匹配 → 2D↔3D 对应 →
   ``cv2.solvePnPRansac`` → 反推新的 ``T``（tools/map_relocalize.py）。

约定
----
* 地图 3D 点在桌面系 **world**（cm，z 含 ``desk_height_cm``），与
  ``Calib.matrix`` 的输出一致；重定位得到的矩阵可直接 ``Calib.load`` 读。
* 彩色内参无标定：按 ``vision.depth.color_hfov_deg / color_vfov_deg`` 的
  视场角算 ``fx/fy``，主点取图心；无 D2C 时彩色关键点→深度像素用
  ``depth.color_to_depth_point`` 近似。
* 只依赖 numpy + cv2（惰性 import，没装时 import 本模块不受影响）。
"""
from __future__ import annotations

import json
import math
import time
from pathlib import Path

SCALE_MM_TO_CM = 0.1


# ---------------------------------------------------------------- 纯数学工具

def color_intrinsics(width: int, height: int, hfov_deg: float = 80.9,
                     vfov_deg: float = 51.7) -> tuple[float, float, float, float]:
    """彩色相机近似内参 ``(fx, fy, cx, cy)``（视场角 → 焦距，主点取图心）。"""
    w, h = int(width), int(height)
    fx = w / (2.0 * math.tan(math.radians(float(hfov_deg)) / 2.0))
    fy = h / (2.0 * math.tan(math.radians(float(vfov_deg)) / 2.0))
    return float(fx), float(fy), w / 2.0, h / 2.0


def T_from_pnp(R, t_cm):
    """solvePnP 结果 → ``Calib.matrix`` 形式的 T（相机 mm → 桌面 cm）。

    solvePnP 给出 ``p_cam_cm = R @ p_desk_cm + t``（桌点→相机）；取逆并换单位：
    ``p_desk = R^T @ (0.1 * p_cam_mm - t)``。
    """
    import numpy as np
    R = np.asarray(R, dtype=np.float64).reshape(3, 3)
    t = np.asarray(t_cm, dtype=np.float64).reshape(3)
    T = np.eye(4, dtype=np.float64)
    T[:3, :3] = SCALE_MM_TO_CM * R.T
    T[:3, 3] = -(R.T @ t)
    return T


# ---------------------------------------------------------------- 地图构建

def _depth_at(depth_mm, u: float, v: float, radius: int,
              min_mm: float, max_mm: float):
    """在 (u,v) 邻域取有效深度中位数；0/超距/越界返回 None。"""
    import numpy as np
    h, w = depth_mm.shape[:2]
    ui, vi = int(round(u)), int(round(v))
    if ui < 0 or vi < 0 or ui >= w or vi >= h:
        return None
    r = max(0, int(radius))
    x1, x2 = max(0, ui - r), min(w, ui + r + 1)
    y1, y2 = max(0, vi - r), min(h, vi + r + 1)
    patch = np.asarray(depth_mm[y1:y2, x1:x2], dtype=np.float64)
    valid = patch[(patch > min_mm) & (patch < max_mm)]
    if valid.size == 0:
        return None
    return float(np.median(valid))


def build_map(frames, T, *, nfeatures: int = 1200,
              min_mm: float = 300.0, max_mm: float = 6000.0,
              radius: int = 2, hfov_deg: float = 80.9,
              vfov_deg: float = 51.7, max_points: int = 40000) -> dict:
    """多帧彩色+深度 → ORB 描述子 + 桌面系 3D 点地图。

    ``frames`` 每项：``{"image": BGR, "depth_mm": uint16, "intr": Intrinsics,
    "hfov_deg": 可选, "vfov_deg": 可选}``。返回
    ``{"descriptors": (N,32) uint8, "points": (N,3) float64, "stats": {...}}``。
    """
    import cv2
    import numpy as np
    from .depth import camera_point, color_to_depth_point

    T = np.asarray(T, dtype=np.float64).reshape(4, 4)
    orb = cv2.ORB_create(nfeatures=int(nfeatures))
    descs, pts = [], []
    used = 0
    for frame in frames:
        image = frame.get("image")
        depth = frame.get("depth_mm")
        intr = frame.get("intr")
        if image is None or depth is None or intr is None:
            continue
        ch, cw = image.shape[:2]
        gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
        kp, des = orb.detectAndCompute(gray, None)
        if des is None or len(kp) == 0:
            continue
        hf = float(frame.get("hfov_deg", hfov_deg) or hfov_deg)
        vf = float(frame.get("vfov_deg", vfov_deg) or vfov_deg)
        f_desc, f_pts = [], []
        for key, d in zip(kp, des):
            u, v = key.pt
            du, dv = color_to_depth_point(u, v, cw, ch, intr,
                                          hfov_deg=hf, vfov_deg=vf)
            z = _depth_at(depth, du, dv, radius, min_mm, max_mm)
            if z is None:
                continue
            X, Y, Z = camera_point(du, dv, z, intr)
            pw = (np.array([X, Y, Z, 1.0], dtype=np.float64) @ T.T)[:3]
            f_pts.append(pw)
            f_desc.append(d)
        if f_pts:
            descs.append(np.stack(f_desc).astype(np.uint8))
            pts.append(np.stack(f_pts))
            used += 1
    if not pts:
        return {"descriptors": np.zeros((0, 32), dtype=np.uint8),
                "points": np.zeros((0, 3), dtype=np.float64),
                "stats": {"frames": 0, "keypoints": 0}}
    D = np.vstack(descs)
    P = np.vstack(pts)
    if len(P) > int(max_points):
        idx = np.linspace(0, len(P) - 1, int(max_points)).astype(int)
        D, P = D[idx], P[idx]
    stats = {"frames": used, "keypoints": int(len(P)),
             "min_mm": float(min_mm), "max_mm": float(max_mm),
             "nfeatures": int(nfeatures)}
    return {"descriptors": D, "points": P, "stats": stats}


# ---------------------------------------------------------------- 存取

def save_map(map_dir, map_data: dict, meta: dict) -> Path:
    """写 ``map.npz``（描述子+3D 点）+ ``map_meta.json``；返回目录。"""
    import numpy as np
    p = Path(map_dir)
    p.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(p / "map.npz",
                        descriptors=np.asarray(map_data["descriptors"], dtype=np.uint8),
                        points=np.asarray(map_data["points"], dtype=np.float64))
    payload = dict(meta)
    payload.update(map_data.get("stats") or {})
    payload.setdefault("created", time.strftime("%Y-%m-%dT%H:%M:%S"))
    (p / "map_meta.json").write_text(
        json.dumps(payload, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    return p


def load_map(path):
    """读地图：``path`` 可以是目录、``map.npz`` 或 ``map_meta.json``。"""
    import numpy as np
    p = Path(path)
    if p.is_file() and p.suffix == ".npz":
        d = p.parent
    elif p.is_file() and p.suffix == ".json":
        d = p.parent
    else:
        d = p
    data = np.load(d / "map.npz", allow_pickle=False)
    map_data = {"descriptors": np.asarray(data["descriptors"]),
                "points": np.asarray(data["points"], dtype=np.float64)}
    meta = {}
    mp = d / "map_meta.json"
    if mp.exists():
        meta = json.loads(mp.read_text(encoding="utf-8"))
    return map_data, meta


# ---------------------------------------------------------------- 重定位

def relocalize(map_data: dict, image, *, intrinsics=None,
               hfov_deg: float = 80.9, vfov_deg: float = 51.7,
               nfeatures: int = 1200, ratio: float = 0.75,
               min_matches: int = 12, min_inliers: int = 10,
               reproj_px: float = 6.0, ransac_iters: int = 400,
               draw: bool = False) -> tuple[object | None, dict]:
    """当前彩色帧 + 地图 → ``(T or None, info)``。

    ``T`` 为新的 相机 mm → 桌面 cm 外参（可直接给 ``Calib.load`` 读）；
    失败时 ``info["ok"]=False`` 且 ``info["reason"]`` 说明原因。``draw=True``
    时返回的 info 里带 ``inlier_pixels``（当前帧内点像素，供画图）。
    """
    import cv2
    import numpy as np
    D = np.asarray(map_data.get("descriptors"))
    P = np.asarray(map_data.get("points"), dtype=np.float64)
    info: dict = {"ok": False, "matches": 0, "inliers": 0,
                  "reproj_median_px": None, "reason": None}
    if D.size == 0 or len(P) == 0:
        info["reason"] = "地图为空：先用 tools/map_capture.py 采集建图"
        return None, info
    if image is None:
        info["reason"] = "没有当前帧"
        return None, info
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    h, w = gray.shape[:2]
    if intrinsics is None:
        intrinsics = color_intrinsics(w, h, hfov_deg, vfov_deg)
    fx, fy, cx, cy = (float(v) for v in intrinsics)
    K = np.array([[fx, 0.0, cx], [0.0, fy, cy], [0.0, 0.0, 1.0]], dtype=np.float64)
    orb = cv2.ORB_create(nfeatures=int(nfeatures))
    kp, des = orb.detectAndCompute(gray, None)
    if des is None or len(kp) == 0:
        info["reason"] = "当前帧没有足够的特征点"
        return None, info
    matcher = cv2.BFMatcher(cv2.NORM_HAMMING)
    try:
        knn = matcher.knnMatch(des, D, k=2)
    except cv2.error as exc:
        info["reason"] = f"特征匹配失败：{exc}"
        return None, info
    best: dict[int, object] = {}
    for pair in knn:
        if len(pair) < 2:
            continue
        m, n = pair[0], pair[1]
        if m.distance < float(ratio) * n.distance:
            cur = best.get(m.trainIdx)
            if cur is None or m.distance < cur.distance:
                best[m.trainIdx] = m
    info["matches"] = len(best)
    if len(best) < int(min_matches):
        info["reason"] = (f"匹配点太少（{len(best)} < {min_matches}）：画面和地图差异大，"
                          "环境变了就重新采集地图，或先用 A4 纸标定")
        return None, info
    img_pts = np.array([kp[m.queryIdx].pt for m in best.values()], dtype=np.float64)
    obj_pts = np.array([P[m.trainIdx] for m in best.values()], dtype=np.float64)
    try:
        ok, rvec, tvec, inliers = cv2.solvePnPRansac(
            obj_pts, img_pts, K, None, iterationsCount=int(ransac_iters),
            reprojectionError=float(reproj_px), confidence=0.999,
            flags=cv2.SOLVEPNP_EPNP)
    except cv2.error as exc:
        info["reason"] = f"PnP 求解失败：{exc}"
        return None, info
    n_inl = 0 if inliers is None else int(len(inliers))
    if not ok or n_inl < int(min_inliers):
        info["inliers"] = n_inl
        info["reason"] = f"PnP 内点不足（{n_inl} < {min_inliers}）"
        return None, info
    inl = inliers.reshape(-1)
    try:
        rvec, tvec = cv2.solvePnPRefineLM(obj_pts[inl], img_pts[inl], K, None,
                                          rvec, tvec)
    except cv2.error:
        pass
    proj, _ = cv2.projectPoints(obj_pts[inl], rvec, tvec, K, None)
    err = np.linalg.norm(proj.reshape(-1, 2) - img_pts[inl], axis=1)
    R, _ = cv2.Rodrigues(rvec)
    T = T_from_pnp(R, tvec.reshape(3))
    info.update({
        "ok": True,
        "inliers": int(n_inl),
        "inlier_ratio": round(n_inl / float(len(best)), 3),
        "reproj_median_px": round(float(np.median(err)), 2),
        "reproj_p95_px": round(float(np.percentile(err, 95)), 2),
    })
    if draw:
        info["inlier_pixels"] = [[round(float(p[0]), 1), round(float(p[1]), 1)]
                                 for p in img_pts[inl]]
    return T, info


__all__ = ["SCALE_MM_TO_CM", "color_intrinsics", "T_from_pnp", "build_map",
           "save_map", "load_map", "relocalize"]
