"""视觉引擎：一帧 → 物品检测 + 骨架 + 驼背判定 → 统一 JSON。

这是 S02 的主入口。demo 和 runtime 都只跟它打交道，不直接碰 ultralytics：

    engine = VisionEngine(cfg)
    payload = engine.process(frame)                  # 无深度：mode=approx
    payload = engine.process(frame, depth=depth)     # 有深度：mode=depth

输出契约（``payload``）
----------------------
::

    {
      "source": "vision",
      "ts": 1765...,                  # epoch 秒
      "frame": {"width": 640, "height": 480},
      "depth": {"available": true, "mode": "depth"},
      "detections": [
        {"id": 3, "name": "杯子", "conf": 0.91,
         "box": [176, 318, 252, 396], "center": [214.0, 357.0],
         "frame": "desk", "unit": "cm",     # 坐标系/单位：见 docs/坐标系规范.md
         "x": 21.4, "y": 7.8, "z": 7.2,     # 桌面坐标 cm（无效时三者都是 null）
         "n_points": 128, "valid": true, "reason": null,
         "mode": "depth",                    # depth | approx
         # 仅 depth+valid 且开启稳定化时有：1.5s 滑窗中位数 + 稳定判定
         "n_samples": 30, "std_cm": 0.6, "stable": true}
      ],
      "pose": {
        "present": true, "box": [...], "conf": 0.93,
        "landmarks": [[x, y, vis] x17],
        "angle": 31.2, "status": "hunch" | "upright" | "unknown",
        "hunched": true, "alert": false,
        "depth_mm": 812.0                   # 只有 depth+calib 且躯干可见时才有
      }
    }

规则（按 docs/坐标系规范.md，评审 bailiudada 要求）：

* ``valid`` = 这条坐标能否直接用于控制机械臂。为 false 时 ``x/y/z`` 必须是 null，
  ``reason`` 说明原因：``no_depth`` / ``out_of_range`` / ``sparse`` / ``no_calib`` / ``low_conf``。
* 有深度、已标定：``x/y`` 取框内有效点云中位数，``z`` 取 90 分位（物体上表面），
  ``n_points`` 是参与计算的点数，少于 ``vision.depth.min_points`` 判 ``sparse``。
* 有深度、没标定：没有可信坐标，全部 null（``reason=no_calib``）。
* 没深度：沿用 ``pixel_to_desk`` 的近似坐标、``mode=approx``、``n_points=0``；
  只够"大概指个方向"，不应拿去闭环控制。
"""
from __future__ import annotations

import time
from pathlib import Path
from typing import Any

from ..config import settings
from .base import Detection, HunchMonitor, detections_to_ctx, pixel_to_desk
from .posture import estimate as estimate_posture
from .stabilize import CoordinateStabilizer
from .track import BoxTracker
from .memory import DeskMemory
from .yolo import YoloDetector, YoloPose


def measurement_fields(x=None, y=None, z=None, *, n_points: int = 0,
                       mode: str = "approx", reason: str | None = None,
                       frame: str = "desk", unit: str = "cm") -> dict:
    """按规范拼一条检测的坐标字段。纯 Python，CI（不装 numpy）也能测。"""
    valid = x is not None and y is not None and z is not None
    if not valid and reason is None:
        reason = "no_depth"
    if valid:
        reason = None
        x, y, z = round(float(x), 1), round(float(y), 1), round(float(z), 1)
    return {"x": x, "y": y, "z": z, "n_points": int(n_points),
            "valid": bool(valid), "reason": reason,
            "frame": frame, "unit": unit, "mode": mode}


class VisionEngine:
    """检测 + 骨架 + 驼背 + 跟踪，一个实例可以跨帧持有状态（id/计时）。"""

    def __init__(self, cfg: dict | None = None, detector: Any = None,
                 pose: Any = None, tracker: BoxTracker | None = None):
        cfg = cfg or {}
        v = settings.get(cfg, "vision", {}) or {}
        self.cfg = v
        self.memory = DeskMemory(v.get("memory_ttl_s"))
        self._calib_stamp = None
        self._memory_frame = None
        self.conf = float(v.get("conf", 0.35))
        self.threshold = float(v.get("hunch_angle_deg", 25.0))
        self.span_cm = float(v.get("desk_span_cm", 40.0))
        self.near_cm = float(v.get("desk_near_cm", 5.0))

        if detector is None:
            detector = YoloDetector(
                model=v.get("detector", "yolo11n.pt"),
                conf=self.conf,
                imgsz=int(v.get("imgsz", 640)),
                device=v.get("device", "auto"),
                name_zh=bool(v.get("name_zh", True)),
                desk_span_cm=self.span_cm,
                desk_near_cm=self.near_cm,
            )
        if pose is None:
            pose = YoloPose(
                model=v.get("pose_model", "yolo11n-pose.pt"),
                conf=float(v.get("pose_conf", 0.30)),
                imgsz=int(v.get("imgsz", 640)),
                device=v.get("device", "auto"),
            )
        self.detector = detector
        self.pose_model = pose
        self.tracker = tracker or BoxTracker()
        self.hunch = HunchMonitor(
            angle_deg=self.threshold,
            hold_s=float(v.get("hunch_hold_s", 3.0)),
            cooldown_s=float(v.get("hunch_cooldown_s", 30.0)),
        )

        d = v.get("depth", {}) or {}
        self.depth_enabled = bool(d.get("enabled", False))
        self.min_points = int(d.get("min_points", 30))
        self.aim_top = bool(d.get("aim_top", False))
        self.max_mm = float(d.get("max_range_cm", 120.0)) * 10.0
        self.calib_file = d.get("calib") or ""
        # 彩色/深度未做 D2C：彩色框先按视场角近似换算到深度像素再量。都可由配置覆盖。
        self.color_hfov = float(d.get("color_hfov_deg", 80.9))
        self.color_vfov = float(d.get("color_vfov_deg", 51.7))
        # latest_T.json 里若带 A4 自标定的彩色内参 {fx,fy,cx,cy}，优先用它做彩→深框对齐
        self.color_intrinsics = None
        self._calib = None
        self._calib_loaded = False

        # 坐标时间稳定化：同一跟踪 id 的滑窗中位数 + 波动判定（灯座照准只认 stable）
        st = v.get("stabilize", {}) or {}
        self.stabilizer = (
            CoordinateStabilizer(
                window_s=float(st.get("window_s", 1.5)),
                min_samples=int(st.get("min_samples", 8)),
                max_std_cm=float(st.get("max_std_cm", 2.0)),
            ) if bool(st.get("enabled", True)) else None
        )

    # ---------------- 单帧处理 ----------------
    def detect(self, frame) -> list[Detection]:
        """兼容 ``vision.base.Detector`` 协议。"""
        return self.detector.detect(frame)

    def close(self) -> None:
        for obj in (self.detector, self.pose_model):
            try:
                obj.close()
            except Exception:
                pass

    # ---------------- 主入口 ----------------
    def process(self, frame, now: float | None = None,
                depth: Any = None) -> dict:
        """跑完整链路，返回上面的 JSON 契约。

        ``depth`` 是 ``vision.depth.DepthFrame``（与 RGB 已对齐）。传了深度但
        ``calib`` 文件不存在时，检测坐标全部 null 并标 ``reason=no_calib``，
        不会假装有测量值。
        """
        if frame is None:
            if self.stabilizer:
                self.stabilizer.reset()
            self.memory.reset()
            return self._empty_payload()

        mode = "depth" if depth is not None else "approx"
        h, w = frame.shape[:2]
        dets = self.detector.detect(frame)

        boxes = [d.box or (0, 0, 0, 0) for d in dets]
        ids = self.tracker.update([(b, d.name) for b, d in zip(boxes, dets)])

        pose = self.pose_model.estimate(frame)
        angle = pose.get("angle") if pose else None
        alert = self.hunch.update(angle, now)
        if pose is not None:
            pose = dict(pose)
            pose.pop("keypoints", None)       # numpy 不序列化，landmarks 已够用
            pose["present"] = True
            pose["status"] = ("unknown" if angle is None
                              else ("hunch" if angle >= self.threshold else "upright"))
            pose["hunched"] = self.hunch.hunched
            pose["alert"] = bool(alert)

        calib = self._calibration() if depth is not None else None
        now_ts = time.time() if now is None else float(now)
        raw = []
        det_json = [self._det_to_json(d, i, depth, calib, (w, h), now=now_ts, raw=raw)
                    for d, i in zip(dets, ids)]
        memory = {}
        if depth is not None and calib is not None:
            key = (calib, w, h, depth.intr.width, depth.intr.height)
            if self._memory_frame != key:
                self.memory.reset()
                self._memory_frame = key
            memory["memory"] = self.memory.update(
                raw, now_ts, lambda box: self._center_depth(box, depth, w, h))
        elif self._memory_frame is not None:
            self._memory_frame = None
            if self.stabilizer:
                self.stabilizer.reset()
            self.memory.reset()
        if depth is not None and calib is not None and pose:
            self._pose_depth(pose, depth, calib, (w, h))

        return {
            "source": "vision",
            "ts": round(time.time(), 3),
            "frame": {"width": int(w), "height": int(h)},
            "detections": det_json,
            **memory,
            "depth": {"available": depth is not None, "mode": mode},
            "pose": pose,
        }

    # ---------------- 深度 ----------------
    def _calibration(self):
        """懒加载 4×4 外参；找不到就返回 None（坐标会标 no_calib）。"""
        if self.calib_file:
            try:
                path = next((p for p in self._calib_candidates() if p.is_file()), None)
                stamp = (path, path.stat().st_mtime_ns) if path else None
            except OSError:
                stamp = None
            if stamp != self._calib_stamp:
                self._calib_stamp = stamp
                self._calib_loaded = False
                self.color_intrinsics = None
                self.memory.reset()
                if self.stabilizer:
                    self.stabilizer.reset()
        if not self._calib_loaded:
            self._calib_loaded = True
            self._calib = None
            if self.calib_file:
                from .depth import Calib
                for cand in self._calib_candidates():
                    if cand.is_file():
                        self._load_calib_fov(cand)
                        try:
                            self._calib = Calib.load(cand)
                        except (ValueError, OSError, KeyError, TypeError):
                            self._calib = None
                        break
        return self._calib

    def _load_calib_fov(self, path) -> None:
        """latest_T.json 若带 A4 自标定的彩色内参/视场角，优先用它做彩→深框对齐。"""
        try:
            import json
            data = json.loads(Path(path).read_text(encoding="utf-8"))
            ci = data.get("color_intrinsics")
            if isinstance(ci, dict):
                fx, fy = float(ci["fx"]), float(ci["fy"])
                cx, cy = float(ci["cx"]), float(ci["cy"])
                if fx > 10 and fy > 10:
                    self.color_intrinsics = {"fx": fx, "fy": fy, "cx": cx, "cy": cy}
            fov = data.get("color_fov_deg")
            if fov and len(fov) == 2:
                hf, vf = float(fov[0]), float(fov[1])
                if 10.0 < hf < 170.0 and 10.0 < vf < 170.0:
                    self.color_hfov, self.color_vfov = hf, vf
        except Exception:
            pass

    def _calib_candidates(self) -> list[Path]:
        p = Path(self.calib_file)
        here = Path(__file__).resolve().parents[2]      # host/
        return [p, here / p, Path.cwd() / p]

    def _center_depth(self, box, depth, w, h):
        from .depth import color_box_to_depth_box, sample_depth
        x, y, r, b = color_box_to_depth_box(
            box, w, h, depth.intr, hfov_deg=self.color_hfov,
            vfov_deg=self.color_vfov, color_intrinsics=self.color_intrinsics)
        dx, dy = (r-x)//4, (b-y)//4
        z, count = sample_depth(depth.depth_mm, (x+dx, y+dy, r-dx, b-dy),
                                max_mm=self.max_mm)
        return z if count >= 30 else None

    def _det_to_json(self, d: Detection, det_id: int,
                     depth: Any, calib: Any, frame_size=None,
                     now: float | None = None, raw=None) -> dict:
        box = list(d.box) if d.box else None
        center = ([round((box[0] + box[2]) / 2.0, 1),
                   round((box[1] + box[3]) / 2.0, 1)] if box else None)
        item = {"id": int(det_id), "name": d.name,
                "conf": round(float(d.conf), 3), "box": box, "center": center}

        if depth is None or box is None:
            # 没深度：pixel_to_desk 近似，mode=approx；只够指个大概方向
            item.update(measurement_fields(d.x, d.y, 0.0, n_points=0,
                                           mode="approx"))
            return item

        # 彩色框 → 深度像素框（FOV 近似对齐；有 D2C 时把两视场设成一致即可退化为恒等）
        from .depth import color_box_to_depth_box
        fw, fh = frame_size or (depth.intr.width or 640, depth.intr.height or 480)
        box_d = color_box_to_depth_box(box, int(fw), int(fh), depth.intr,
                                       hfov_deg=self.color_hfov,
                                       vfov_deg=self.color_vfov,
                                       color_intrinsics=self.color_intrinsics)
        if calib is None:
            from .depth import sample_depth
            _, n = sample_depth(depth.depth_mm, box_d, max_mm=self.max_mm)
            item.update(measurement_fields(None, None, None, n_points=n,
                                           mode="depth", reason="no_calib"))
        else:
            m = calib.measure_box(
                depth.depth_mm, box_d, intr=depth.intr,
                min_points=self.min_points, max_mm=self.max_mm, aim_top=self.aim_top)
            m.update({"frame": "desk", "unit": "cm", "mode": "depth"})
            item.update(m)
            if raw is not None:
                # 用深度相机内参和中心深度估算物品长边，单位 cm。
                observed = dict(item)
                if item.get("valid") and depth.intr.fx > 0 and depth.intr.fy > 0:
                    mm = self._center_depth(box, depth, fw, fh)
                    if mm:
                        x1, y1, x2, y2 = box_d
                        observed["size_cm"] = round(mm / 10 * max(
                            (x2-x1)/depth.intr.fx, (y2-y1)/depth.intr.fy), 1)
                raw.append(observed)
            if self.stabilizer is not None and item.get("valid"):
                st = self.stabilizer.update(
                    det_id, item.get("x"), item.get("y"), item.get("z"),
                    time.time() if now is None else float(now))
                for k in ("x", "y", "z", "n_samples", "std_cm", "stable"):
                    if k in st:
                        item[k] = st[k]
        return item

    def _pose_depth(self, pose: dict, depth: Any, calib: Any,
                    frame_size=None) -> None:
        landmarks = pose.get("landmarks") or []
        u, v = self._pose_center(landmarks)
        if u is None:
            return
        z_mm, desk = self._pose_depth_point(u, v, depth, calib, frame_size, radius=12)
        if desk is None:
            return
        pose["depth_mm"] = round(z_mm, 1)
        pose["desk"] = desk

        # 鼻和眼部至少两个清晰关键点，再用躯干深度排除明显的背景点。
        face = [landmarks[i][:2] for i in (0, 1, 2)
                if i < len(landmarks) and landmarks[i][2] >= 0.55]
        if len(face) < 2:
            return
        fu, fv = (sum(axis) / len(face) for axis in zip(*face))
        face_z, face_desk = self._pose_depth_point(
            fu, fv, depth, calib, frame_size, radius=7, min_points=9,
        )
        if face_desk is not None and abs(face_z - z_mm) <= 400:
            pose["face_px"] = [round(fu, 1), round(fv, 1)]
            pose["face_desk"] = face_desk

    def _pose_depth_point(self, u, v, depth, calib, frame_size, *, radius, min_points=1):
        from .depth import color_to_depth_point, sample_depth
        fw, fh = frame_size or (depth.intr.width or 640, depth.intr.height or 480)
        u, v = color_to_depth_point(u, v, int(fw), int(fh), depth.intr,
                                    hfov_deg=self.color_hfov,
                                    vfov_deg=self.color_vfov,
                                    color_intrinsics=self.color_intrinsics)
        z_mm, count = sample_depth(depth.depth_mm, (u-radius, v-radius, u+radius, v+radius),
                                   max_mm=self.max_mm, step=2)
        if z_mm is None or count < min_points:
            return None, None
        desk = calib.to_desk(u, v, z_mm, depth.intr)
        if desk is None:
            return None, None
        return z_mm, dict(x=desk[0], y=desk[1], z=desk[2], frame="desk", unit="cm")

    @staticmethod
    def _pose_center(landmarks: list) -> tuple[float | None, float | None]:
        """肩+髋的可见中点：比取头部更稳（低头/抬头时骨架也大致跟着躯干）。"""
        pts = [landmarks[i][:2] for i in (5, 6, 11, 12)
               if i < len(landmarks) and landmarks[i][2] > 0.3]
        if not pts:
            return None, None
        return (sum(p[0] for p in pts) / len(pts),
                sum(p[1] for p in pts) / len(pts))

    def to_ctx(self, dets: list[Detection]) -> list[dict]:
        """转 ``ContextManager.set_objects()`` 的形状（只保留 name/conf/x/y/z）。"""
        return detections_to_ctx(dets)

    def _empty_payload(self) -> dict:
        return {"source": "vision", "ts": round(time.time(), 3),
                "frame": {"width": 0, "height": 0},
                "detections": [],
                "depth": {"available": False, "mode": "approx"},
                "pose": None}


def desk_xy(px: float, py: float, frame_w: int, frame_h: int,
            span_cm: float = 40.0, near_cm: float = 5.0) -> tuple[float, float]:
    """给外部（比如自制标定脚本）复用的像素→桌面坐标，避免两套换算。"""
    return pixel_to_desk(px, py, frame_w, frame_h, span_cm=span_cm, near_cm=near_cm)


__all__ = ["VisionEngine", "desk_xy", "estimate_posture", "measurement_fields"]
