"""视觉模块的对外入口。

``yolo``/``engine`` 在 import 时不会加载 torch——真正推理时才 import ultralytics，
所以没装 GPU 依赖时，``base``/``posture``/``track`` 的测试照样能跑。
"""
from .base import (Detection, Detector, HunchMonitor, NullDetector,
                   detections_to_ctx, pixel_to_desk)
from .depth import (DeskCalibration, DepthFrame, Intrinsics, desk_point,
                    load_calibration, sample_depth)
from .engine import VisionEngine
from .posture import COCO17_NAMES, estimate, torso_tilt_deg
from .track import BoxTracker, iou
from .yolo import NAME_ZH, YoloDetector, YoloPose

__all__ = [
    "Detection", "Detector", "HunchMonitor", "NullDetector",
    "detections_to_ctx", "pixel_to_desk",
    "DeskCalibration", "DepthFrame", "Intrinsics", "desk_point",
    "load_calibration", "sample_depth",
    "VisionEngine", "COCO17_NAMES", "estimate", "torso_tilt_deg",
    "BoxTracker", "iou", "NAME_ZH", "YoloDetector", "YoloPose",
]
