"""把视觉 payload 压成给大模型看的「场景快照 scene_v1」。

为什么需要这一层
----------------
原始 payload（``--jsonl`` / ``--state``）面向程序：含完整 17 点像素骨架、box、
跟踪 id、深度诊断字段，而且每帧都有。直接喂线上模型 token 多、噪声大。
这里只保留模型真正需要的：时间、谁在桌前/状态、每个可见物品的名字 + 置信度 +
「最中间的位置」（像素 / 归一化 0~1 / 桌面系 cm），以及归一化后的骨架。

字段约定（``v = scene_v1``）
--------------------------
* ``ts`` : epoch 秒（同 payload）；``updated`` : ISO 本地时间
* ``person`` : ``present``、``posture`` (upright|hunch|unknown)、``hunch``、``alert``、
  ``lean_deg``（髋→肩前倾角）、``conf``、``box_px``、``center_px``、``center_norm``、
  ``pos_cm``（桌面系 x,y,z；没深度时 null）、``skeleton`` 17 × [x_norm, y_norm, vis]
  （键点顺序见 ``skeleton_order``，COCO-17）
* ``objects`` : 每项 ``id``、``name``、``conf``、``center_px``、``center_norm``、
  ``box_px``、``pos_cm``、``valid``、``mode`` (approx|depth)、``reason``
* ``center_norm`` 归一化像素：左上原点，x 向右、y 向下，0~1（x/w, y/h）
* ``pos_cm`` 桌面系 cm：原点 = 底座旋转轴与桌面交点，x 前、y 左、z 上；
  ``mode=approx`` 时只是粗略占位，不可用于闭环控制

纯 Python、无 numpy，CI 里可直接测。
"""
from __future__ import annotations

import time
from datetime import datetime
from typing import Any

VERSION = "scene_v1"
SKELETON_ORDER = (
    "nose", "left_eye", "right_eye", "left_ear", "right_ear",
    "left_shoulder", "right_shoulder", "left_elbow", "right_elbow",
    "left_wrist", "right_wrist", "left_hip", "right_hip",
    "left_knee", "right_knee", "left_ankle", "right_ankle",
)


def _num(v: Any) -> float | None:
    if isinstance(v, bool) or not isinstance(v, (int, float)):
        return None
    return float(v)


def _norm(cx, cy, w, h) -> list[float] | None:
    if cx is None or cy is None or not w or not h:
        return None
    return [round(cx / w, 3), round(cy / h, 3)]


def _pos(obj: dict, *, kind: str) -> list[float] | None:
    if kind == "object":
        x, y, z = _num(obj.get("x")), _num(obj.get("y")), _num(obj.get("z"))
    else:
        desk = obj.get("desk") if isinstance(obj.get("desk"), dict) else {}
        x, y, z = _num(desk.get("x")), _num(desk.get("y")), _num(desk.get("z"))
    if x is None or y is None or z is None:
        return None
    return [round(x, 1), round(y, 1), round(z, 1)]


def _iso(ts: Any) -> str | None:
    if _num(ts) is None:
        return None
    try:
        return datetime.fromtimestamp(float(ts)).astimezone().isoformat(timespec="seconds")
    except (TypeError, ValueError, OSError):
        return None


def to_ai_snapshot(payload: dict | None, *, max_objects: int = 20) -> dict:
    """视觉 payload → 给大模型看的一帧紧凑场景快照。"""
    payload = payload if isinstance(payload, dict) else {}
    frame = payload.get("frame") or {}
    w = int(frame.get("width") or 0) or None
    h = int(frame.get("height") or 0) or None

    ts = payload.get("ts")
    ts = float(ts) if _num(ts) is not None else round(time.time(), 3)
    out: dict[str, Any] = {
        "v": VERSION,
        "ts": ts,
        "updated": _iso(ts),
        "frame": {"w": w, "h": h},
        "person": {"present": False},
        "objects": [],
        "count": 0,
        "truncated": False,
        "skeleton_order": list(SKELETON_ORDER),
        "note": "center_norm 为归一化像素(0~1，左上原点)；pos_cm 为桌面系 cm；mode=approx 仅占位",
    }

    # ---- 人 / 骨架状态 ----
    pose = payload.get("pose") or {}
    if isinstance(pose, dict) and pose.get("present"):
        landmarks = pose.get("landmarks") or []
        skeleton: list = []
        for lm in landmarks[:17]:
            try:
                x, y = float(lm[0]), float(lm[1])
                vis = float(lm[2]) if len(lm) > 2 else 1.0
            except (TypeError, ValueError, IndexError):
                skeleton.append(None)
                continue
            if w and h:
                skeleton.append([round(x / w, 3), round(y / h, 3), round(vis, 2)])
            else:
                skeleton.append([round(x, 1), round(y, 1), round(vis, 2)])
        while len(skeleton) < 17:
            skeleton.append(None)

        # 中心优先用肩/髋中点（和引擎取深度的点一致），拿不到再退回框中心
        pts = []
        for i in (5, 6, 11, 12):
            if i < len(landmarks):
                try:
                    if len(landmarks[i]) >= 3 and float(landmarks[i][2]) > 0.3:
                        pts.append((float(landmarks[i][0]), float(landmarks[i][1])))
                except (TypeError, ValueError):
                    pass
        box = pose.get("box")
        center = None
        if pts:
            center = [round(sum(p[0] for p in pts) / len(pts), 1),
                      round(sum(p[1] for p in pts) / len(pts), 1)]
        elif isinstance(box, (list, tuple)) and len(box) >= 4:
            center = [round((float(box[0]) + float(box[2])) / 2.0, 1),
                      round((float(box[1]) + float(box[3])) / 2.0, 1)]

        lean = _num(pose.get("angle"))
        out["person"] = {
            "present": True,
            "posture": str(pose.get("status") or "unknown"),
            "hunch": bool(pose.get("hunched")),
            "alert": bool(pose.get("alert")),
            "lean_deg": round(lean, 1) if lean is not None else None,
            "conf": round(_num(pose.get("conf")) or 0.0, 3),
            "box_px": ([int(v) for v in box]
                       if isinstance(box, (list, tuple)) and len(box) >= 4 else None),
            "center_px": center,
            "center_norm": _norm(center[0], center[1], w, h) if center else None,
            "pos_cm": _pos(pose, kind="pose"),
            "skeleton": skeleton,
        }

    # ---- 物品 ----
    items = [d for d in (payload.get("detections") or [])
             if isinstance(d, dict) and d.get("name")]
    out["count"] = len(items)
    out["truncated"] = len(items) > max_objects
    objs = []
    for d in items[:max_objects]:
        cx = cy = None
        c = d.get("center")
        if isinstance(c, (list, tuple)) and len(c) >= 2:
            cx, cy = _num(c[0]), _num(c[1])
        box = d.get("box")
        if (cx is None or cy is None) and isinstance(box, (list, tuple)) and len(box) >= 4:
            cx = (float(box[0]) + float(box[2])) / 2.0
            cy = (float(box[1]) + float(box[3])) / 2.0
        center_px = ([round(cx, 1), round(cy, 1)]
                     if cx is not None and cy is not None else None)
        pos = _pos(d, kind="object")
        # 旧版 engine 的 detection 只有 x/y/z（没有 valid 键）：有 pos 就当 approx 有效；
        # 新版则严格尊重 valid（depth 模式 invalid 时 pos_cm 为 None 或不可用）。
        valid = bool(d["valid"]) if "valid" in d else pos is not None
        objs.append({
            "id": d.get("id"),
            "name": str(d["name"]),
            "conf": round(_num(d.get("conf")) or 0.0, 3),
            "center_px": center_px,
            "center_norm": _norm(cx, cy, w, h) if center_px else None,
            "box_px": list(box) if isinstance(box, (list, tuple)) else box,
            "pos_cm": pos,
            "valid": valid,
            "mode": d.get("mode") or "approx",
            "reason": d.get("reason"),
        })
    out["objects"] = objs
    return out


__all__ = ["VERSION", "SKELETON_ORDER", "to_ai_snapshot"]
