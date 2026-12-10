"""COCO-17 骨架 → 人体姿态角（驼背 / 前倾）。

YOLO11-pose 输出的就是 COCO-17，和面板 ``pose.landmarks`` 同一套顺序，
所以这里**不需要** MediaPipe 的 33→17 映射，也不依赖 MediaPipe。

角度定义
--------
``torso_tilt_deg``：髋中点 → 肩中点 相对画面竖直方向的夹角，0° = 坐直。

驼背时肩相对髋向前平移，这个角会变大；背到 25° 左右肉眼已经很明显。
``angle`` 字段直接喂给 ``HunchMonitor``，所以语义是「前倾角」而不是「弯曲度」。

限制（重要）
------------
* 机位在正前方时，前倾在图像上主要表现为**躯干变短**而不是倾斜，角度会偏小；
  三脚架摆在 45° 侧前方、并且画面里能看到**髋部**时最可靠。
* 髋部不可见（只拍到上半身）时返回 ``None``。``HunchMonitor`` 把 ``None``
  当作"没驼背/人不在"处理，不会误报，但也意味着**永远不提醒**——这时要么
  调机位，要么换成基于头部俯角的方案。
* 深色衣服、手臂遮挡会让髋部置信度掉到阈值以下，同样返回 ``None``。
"""
from __future__ import annotations

import math
from typing import Any, Iterable, Sequence

# COCO-17 顺序（Ultralytics 官方，与 panel/draw.py 一致）
COCO17_NAMES = [
    "nose", "left_eye", "right_eye", "left_ear", "right_ear",
    "left_shoulder", "right_shoulder", "left_elbow", "right_elbow",
    "left_wrist", "right_wrist", "left_hip", "right_hip",
    "left_knee", "right_knee", "left_ankle", "right_ankle",
]

NOSE = 0
LEFT_EAR = 3
RIGHT_EAR = 4
LEFT_SHOULDER = 5
RIGHT_SHOULDER = 6
LEFT_HIP = 11
RIGHT_HIP = 12

DEFAULT_MIN_SCORE = 0.3


def _xy(kpts: Sequence, i: int, min_score: float = DEFAULT_MIN_SCORE):
    """取第 i 个关键点的 (x, y)，不可信就返回 None。"""
    try:
        pt = kpts[i]
        x, y = float(pt[0]), float(pt[1])
        score = float(pt[2]) if len(pt) > 2 else 1.0
    except (IndexError, TypeError, ValueError):
        return None
    if score < min_score or not (math.isfinite(x) and math.isfinite(y)):
        return None
    return x, y


def _mid(kpts: Sequence, i: int, j: int,
         min_score: float = DEFAULT_MIN_SCORE):
    a = _xy(kpts, i, min_score)
    b = _xy(kpts, j, min_score)
    if a is None or b is None:
        return None
    return (a[0] + b[0]) / 2.0, (a[1] + b[1]) / 2.0


def torso_tilt_deg(kpts: Sequence,
                   min_score: float = DEFAULT_MIN_SCORE) -> float | None:
    """髋中点→肩中点的前倾角（度）。髋或肩不可见时返回 None。

    图像 y 轴向下：直立时肩 y 小于髋 y，所以 ``dy = hip_y - sho_y > 0``。
    肩比髋还低说明骨架明显错检，同样返回 None。
    """
    hip = _mid(kpts, LEFT_HIP, RIGHT_HIP, min_score)
    sho = _mid(kpts, LEFT_SHOULDER, RIGHT_SHOULDER, min_score)
    if hip is None or sho is None:
        return None
    dx = sho[0] - hip[0]
    dy = hip[1] - sho[1]
    if dy <= 0:
        return None
    return round(math.degrees(math.atan2(abs(dx), dy)), 1)


def head_drop_ratio(kpts: Sequence,
                    min_score: float = DEFAULT_MIN_SCORE) -> float | None:
    """鼻子到肩线的垂直距离 / 肩宽，仅用于调参观察，不参与报警。

    低头/含胸时这个比值会变小。保留它是因为正面机位下它比倾角更稳，
    以后要换成「正面驼背」指标时可以拿它当输入。
    """
    nose = _xy(kpts, NOSE, min_score)
    ls = _xy(kpts, LEFT_SHOULDER, min_score)
    rs = _xy(kpts, RIGHT_SHOULDER, min_score)
    if nose is None or ls is None or rs is None:
        return None
    shoulder_w = math.dist(ls, rs)
    if shoulder_w <= 0:
        return None
    sho_mid_y = (ls[1] + rs[1]) / 2.0
    return round((sho_mid_y - nose[1]) / shoulder_w, 3)


def estimate(kpts: Sequence, min_score: float = DEFAULT_MIN_SCORE) -> dict:
    """一帧骨架 → 姿态摘要。

    返回 ``{"angle", "torso_tilt_deg", "head_drop", "keypoints_visible"}``，
    ``angle`` 为 None 表示算不出（没看到髋/肩），调用方据此走"不知道"分支。
    """
    angle = torso_tilt_deg(kpts, min_score)
    visible = sum(1 for p in kpts
                  if len(p) > 2 and float(p[2]) >= min_score)
    return {
        "angle": angle,
        "torso_tilt_deg": angle,
        "head_drop": head_drop_ratio(kpts, min_score),
        "keypoints_visible": visible,
    }


def landmarks_for_overlay(kpts: Iterable[Sequence]) -> list[list[float]]:
    """转成面板 ``pose.landmarks`` 要的 ``[[x, y, vis], ...]``。"""
    out: list[list[float]] = []
    for p in kpts:
        x, y = float(p[0]), float(p[1])
        vis = float(p[2]) if len(p) > 2 else 1.0
        out.append([round(x, 1), round(y, 1), round(vis, 3)])
    return out
