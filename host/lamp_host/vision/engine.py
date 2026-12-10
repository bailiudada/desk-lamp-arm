"""视觉引擎：一帧 → 物品检测 + 骨架 + 驼背判定 → 统一 JSON。

这是 S02 的主入口。demo 和 runtime 都只跟它打交道，不直接碰 ultralytics：

    engine = VisionEngine(cfg)
    payload = engine.process(frame)      # 完整 JSON（给面板 / 上下文 / 日志 / LLM）
    objs = engine.detect(frame)          # 兼容 vision.base.Detector 协议

输出契约（``payload``）
-----------------------
::

    {
      "source": "vision",
      "ts": 1765...,                  # epoch 秒
      "frame": {"width": 640, "height": 480},
      "detections": [
        {"id": 3, "name": "杯子", "conf": 0.91,
         "box": [176, 318, 252, 396],     # 像素 x1,y1,x2,y2
         "center": [214.0, 357.0],        # 像素中心
         "x": 21.4, "y": 7.8, "z": 7.2,   # 桌面坐标 cm
         "depth_mm": 820.4}               # 有深度相机时才有：光心到物体 mm
      ],
      "depth": {"available": true},       # 本帧深度是否可用
      "pose": {
        "present": true, "box": [...], "conf": 0.93,
        "landmarks": [[x, y, vis] x17],   # COCO-17，面板直接画
        "angle": 31.2,                    # 前倾角（喂 HunchMonitor 的那个）
        "status": "hunch" | "upright" | "unknown",
        "hunched": true,                  # HunchMonitor 当前是否在计时
        "alert": false                    # 本帧是否触发提醒（过了 3s 持续 + 冷却）
      }
    }

``pose`` 为 None 表示这帧没看到人；``detections`` 里的坐标是近似值，
标定后由 ``pixel_to_desk`` 单点替换成四点单应（不要另起一套坐标系）。

深度
----
``process(frame, depth=DepthFrame(...))`` 传了深度时：``z`` 改成「离桌面高度 cm」
（由安装高度 + 俯角算出），并补 ``depth_mm``；配了 ``vision.desk.calib`` 四点单应时
x/y 也换成标定值。不传深度则行为与老版本完全一致。
"""
from __future__ import annotations

import time
from typing import Any

from ..config import settings
from .base import Detection, HunchMonitor, detections_to_ctx, pixel_to_desk
from .depth import DepthFrame, desk_point, load_calibration, sample_depth
from .posture import estimate as estimate_posture
from .track import BoxTracker
from .yolo import YoloDetector, YoloPose


class VisionEngine:
    """检测 + 骨架 + 驼背 + 跟踪，一个实例可以跨帧持有状态（id/计时）。"""

    def __init__(self, cfg: dict | None = None, detector: Any = None,
                 pose: Any = None, tracker: BoxTracker | None = None):
        v = settings.get(cfg or {}, "vision", {}) or {}
        self.cfg = v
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
        self.max_mm = float(d.get("max_mm", 8000.0))
        self.mount_height_cm = float(d.get("mount_height_cm", 55.0))
        self.tilt_deg = float(d.get("tilt_deg", 0.0))
        self.calib_path = (v.get("desk", {}) or {}).get("calib")
        self._calib = None
        self._calib_loaded = False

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
                depth: DepthFrame | None = None) -> dict:
        """跑完整链路，返回上面的 JSON 契约。

        没检测到人时 ``pose=None``，驼背计时清零（走开了就按坐直处理）。
        传 ``depth``（内参已与 RGB 对齐）会补 3D 高度与真实距离。
        """
        if frame is None:
            return self._empty_payload()

        h, w = frame.shape[:2]
        dets = self.detector.detect(frame)

        # 先跟踪拿稳定 id，再拼 JSON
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

        det_json = [self._det_to_json(d, i) for d, i in zip(dets, ids)]
        if depth is not None:
            self._enrich_depth(det_json, pose, depth)

        out = {
            "source": "vision",
            "ts": round(time.time(), 3),
            "frame": {"width": int(w), "height": int(h)},
            "detections": det_json,
            "depth": self._depth_json(depth),
            "pose": pose,
        }
        return out

    # ---------------- 深度 ----------------
    def _calibration(self):
        """懒加载四点单应；配置为空/文件不存在就回退 pixel_to_desk。"""
        if not self._calib_loaded:
            self._calib = load_calibration(self.calib_path) if self.calib_path else None
            self._calib_loaded = True
        return self._calib

    def _enrich_depth(self, det_json: list[dict], pose: dict | None,
                      depth: DepthFrame) -> None:
        calib = self._calibration()
        for item in det_json:
            if not item.get("box"):
                continue
            z_mm = sample_depth(depth.depth_mm, item["box"], max_mm=self.max_mm)
            if z_mm is None:
                continue                        # 金属/玻璃空洞：保留老近似值
            u, v = item["center"]
            x, y, height = desk_point(
                u, v, z_mm, depth.intr,
                mount_height_cm=self.mount_height_cm, tilt_deg=self.tilt_deg)
            item["depth_mm"] = round(z_mm, 1)
            item["z"] = height
            if calib is not None:
                try:
                    item["x"], item["y"] = calib.to_desk(u, v)
                except ValueError:
                    pass
        if pose and pose.get("landmarks"):
            u, v = self._pose_center(pose["landmarks"])
            if u is not None:
                z_mm = sample_depth(depth.depth_mm,
                                    (u - 8, v - 8, u + 8, v + 8),
                                    max_mm=self.max_mm, min_valid=1)
                if z_mm is not None:
                    _, _, height = desk_point(
                        u, v, z_mm, depth.intr,
                        mount_height_cm=self.mount_height_cm, tilt_deg=self.tilt_deg)
                    pose["depth_mm"] = round(z_mm, 1)
                    pose["height_cm"] = height

    @staticmethod
    def _pose_center(landmarks: list) -> tuple[float | None, float | None]:
        """肩+髋的可见中点：比取头部更稳（低头/抬头时骨架也大致跟着躯干）。"""
        pts = [landmarks[i][:2] for i in (5, 6, 11, 12)
               if i < len(landmarks) and landmarks[i][2] > 0.3]
        if not pts:
            return None, None
        return (sum(p[0] for p in pts) / len(pts),
                sum(p[1] for p in pts) / len(pts))

    @staticmethod
    def _depth_json(depth: DepthFrame | None) -> dict:
        if depth is None:
            return {"available": False}
        i = depth.intr
        return {"available": True, "fx": i.fx, "fy": i.fy,
                "cx": i.cx, "cy": i.cy}

    def _det_to_json(self, d: Detection, det_id: int) -> dict:
        box = list(d.box) if d.box else None
        center = [round((box[0] + box[2]) / 2.0, 1),
                  round((box[1] + box[3]) / 2.0, 1)] if box else None
        return {
            "id": int(det_id),
            "name": d.name,
            "conf": round(float(d.conf), 3),
            "box": box,
            "center": center,
            "x": round(float(d.x), 1),
            "y": round(float(d.y), 1),
            "z": round(float(d.z), 1),
        }

    def to_ctx(self, dets: list[Detection]) -> list[dict]:
        """转 ``ContextManager.set_objects()`` 的形状（只保留 name/conf/x/y/z）。"""
        return detections_to_ctx(dets)

    def _empty_payload(self) -> dict:
        return {"source": "vision", "ts": round(time.time(), 3),
                "frame": {"width": 0, "height": 0},
                "detections": [], "depth": {"available": False}, "pose": None}


def desk_xy(px: float, py: float, frame_w: int, frame_h: int,
            span_cm: float = 40.0, near_cm: float = 5.0) -> tuple[float, float]:
    """给外部（比如自制标定脚本）复用的像素→桌面坐标，避免两套换算。"""
    return pixel_to_desk(px, py, frame_w, frame_h, span_cm=span_cm, near_cm=near_cm)


__all__ = ["VisionEngine", "desk_xy", "estimate_posture"]
