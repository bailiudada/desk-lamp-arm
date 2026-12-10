"""Ultralytics YOLO 检测 + YOLO11-pose 骨架。

选型理由
--------
* 面板的 ``pose.landmarks`` 本来就是 **COCO-17**，YOLO11-pose 原生输出 17 点，
  不需要 MediaPipe 的 33→17 映射（MediaPipe 1.x 还删了 legacy ``mp.solutions``）。
* 检测和姿态共用一套 ultralytics 依赖，模型都只有几 MB，3080 Ti 上两路
  640 分辨率推理加起来也在 10ms 量级，跑 10–15fps 绰绰有余。
* 以后换 RT-DETR/YOLOX 只改本文件，``Detector`` 协议不变。

注意：ultralytics 是 **AGPL-3.0**。仓库公开的话，视觉部分按 AGPL 分发；
作业/内部演示一般没关系，真要规避就换 Apache 许可的 RT-DETR。

本模块 import 时**不**加载 torch/ultralytics，只有第一次 ``predict`` 才 import，
这样没装依赖时单元测试和面板仍能跑。
"""
from __future__ import annotations

from typing import Any

from . import posture
from .base import Detection, pixel_to_desk

# COCO-80 里桌面场景常见的类，翻成中文给面板/上下文用；没收录的保留英文。
NAME_ZH = {
    "person": "人", "cup": "杯子", "bottle": "瓶子", "wine glass": "酒杯",
    "keyboard": "键盘", "mouse": "鼠标", "laptop": "笔记本", "cell phone": "手机",
    "book": "书", "bookcase": "书架", "tv": "显示器", "monitor": "显示器",
    "scissors": "剪刀", "pen": "笔", "pencil case": "笔袋", "backpack": "背包",
    "handbag": "包", "umbrella": "伞", "bowl": "碗", "fork": "叉子",
    "knife": "刀", "spoon": "勺子", "banana": "香蕉", "apple": "苹果",
    "orange": "橙子", "sandwich": "三明治", "chair": "椅子", "dining table": "桌子",
    "remote": "遥控器", "tablet": "平板", "clock": "时钟", "vase": "花瓶",
    "potted plant": "盆栽", "headphones": "耳机", "speaker": "音箱",
    "power bank": "充电宝", "charger": "充电器", "cable": "线缆",
}


def _device_arg(device: Any) -> Any:
    if device is not None and device != "auto":
        return device
    try:
        import torch
        return 0 if torch.cuda.is_available() else "cpu"
    except Exception:
        return "cpu"


class YoloDetector:
    """实现 ``vision.base.Detector``：只返回桌上物品（默认过滤掉 person）。"""

    def __init__(self, model: str = "yolo11n.pt", conf: float = 0.35,
                 imgsz: int = 640, device: Any = "auto", max_det: int = 30,
                 include_person: bool = False, name_zh: bool = True,
                 desk_span_cm: float = 40.0, desk_near_cm: float = 5.0):
        self.model_path = model
        self.conf = float(conf)
        self.imgsz = int(imgsz)
        self.device = _device_arg(device)
        self.max_det = int(max_det)
        self.include_person = bool(include_person)
        self.name_zh = bool(name_zh)
        self.desk_span_cm = float(desk_span_cm)
        self.desk_near_cm = float(desk_near_cm)
        self._model = None

    # ---------------- 生命周期 ----------------
    def _ensure_model(self):
        if self._model is None:
            from ultralytics import YOLO          # 重依赖，按需 import
            self._model = YOLO(self.model_path)
        return self._model

    def close(self) -> None:
        self._model = None
        try:
            import torch
            if torch.cuda.is_available():
                torch.cuda.empty_cache()
        except Exception:
            pass

    # ---------------- 推理 ----------------
    def detect(self, frame) -> list[Detection]:
        if frame is None:
            return []
        model = self._ensure_model()
        result = model.predict(frame, conf=self.conf, imgsz=self.imgsz,
                               device=self.device, max_det=self.max_det,
                               verbose=False)[0]
        boxes = getattr(result, "boxes", None)
        if boxes is None or len(boxes) == 0:
            return []

        h, w = frame.shape[:2]
        xyxy = boxes.xyxy.cpu().numpy()
        confs = boxes.conf.cpu().numpy()
        classes = boxes.cls.cpu().numpy().astype(int)
        names = getattr(result, "names", {}) or {}

        out: list[Detection] = []
        for (x1, y1, x2, y2), c, cls_id in zip(xyxy, confs, classes):
            raw = str(names.get(int(cls_id), cls_id))
            if raw == "person" and not self.include_person:
                continue
            name = NAME_ZH.get(raw, raw) if self.name_zh else raw
            cx, cy = (x1 + x2) / 2.0, (y1 + y2) / 2.0
            desk_x, desk_y = pixel_to_desk(cx, cy, w, h, span_cm=self.desk_span_cm,
                                           near_cm=self.desk_near_cm)
            out.append(Detection(
                name=name, conf=float(c), box=(int(x1), int(y1), int(x2), int(y2)),
                x=desk_x, y=desk_y, z=0.0,
            ))
        out.sort(key=lambda d: d.conf, reverse=True)
        return out


class YoloPose:
    """单人骨架估计。返回面板/上下文要的格式，多人时取框最大的那个。"""

    def __init__(self, model: str = "yolo11n-pose.pt", conf: float = 0.30,
                 imgsz: int = 640, device: Any = "auto"):
        self.model_path = model
        self.conf = float(conf)
        self.imgsz = int(imgsz)
        self.device = _device_arg(device)
        self._model = None

    def _ensure_model(self):
        if self._model is None:
            from ultralytics import YOLO
            self._model = YOLO(self.model_path)
        return self._model

    def close(self) -> None:
        self._model = None

    def estimate(self, frame, hunch_angle_deg: float = 25.0) -> dict | None:
        """返回 ``{"box", "keypoints", "angle", "torso_tilt_deg", ...}``；
        画面里没人/模型不可用返回 None。"""
        if frame is None:
            return None
        model = self._ensure_model()
        result = model.predict(frame, conf=self.conf, imgsz=self.imgsz,
                               device=self.device, verbose=False)[0]
        kps = getattr(result, "keypoints", None)
        if kps is None or kps.data is None or len(kps.data) == 0:
            return None

        data = kps.data.cpu().numpy()            # (n, 17, 3)
        boxes = getattr(result, "boxes", None)
        if boxes is None or len(boxes) == 0:
            idx = 0
            box = None
            person_conf = 1.0
        else:
            xyxy = boxes.xyxy.cpu().numpy()
            areas = (xyxy[:, 2] - xyxy[:, 0]) * (xyxy[:, 3] - xyxy[:, 1])
            idx = int(areas.argmax())            # 取最大框：离镜头最近的人
            box = [int(v) for v in xyxy[idx]]
            person_conf = float(boxes.conf[idx])

        kpts = data[idx]
        post = posture.estimate(kpts)
        angle = post["angle"]
        status = "unknown" if angle is None else (
            "hunch" if angle >= hunch_angle_deg else "upright")
        return {
            "box": box,
            "keypoints": kpts,                   # numpy (17,3)，引擎负责转 list
            "landmarks": posture.landmarks_for_overlay(kpts),
            "angle": angle,
            "torso_tilt_deg": post["torso_tilt_deg"],
            "head_drop": post["head_drop"],
            "keypoints_visible": post["keypoints_visible"],
            "conf": person_conf,
            "status": status,
        }
