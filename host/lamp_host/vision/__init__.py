"""视觉模块的对外入口。

``yolo``/``engine`` 在 import 时不会加载 torch——真正推理时才 import ultralytics，
所以没装 GPU 依赖时，``base``/``posture``/``track`` 的测试照样能跑。
``depth`` 依赖 numpy（相机侧才会用），这里**不**顶层导入，避免 CI 缺 numpy 时炸。
"""
from .base import (Detection, Detector, HunchMonitor, NullDetector,
                   detections_to_ctx, pixel_to_desk)
from .engine import VisionEngine, measurement_fields
from .posture import COCO17_NAMES, estimate, torso_tilt_deg
from .track import BoxTracker, iou
from .yolo import NAME_ZH, YoloDetector, YoloPose

__all__ = [
    "Detection", "Detector", "HunchMonitor", "NullDetector",
    "detections_to_ctx", "pixel_to_desk", "measurement_fields",
    "VisionEngine", "COCO17_NAMES", "estimate", "torso_tilt_deg",
    "BoxTracker", "iou", "NAME_ZH", "YoloDetector", "YoloPose",
]
