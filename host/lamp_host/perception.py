"""仅使用同帧骨架和检测框。时间以相机采样为准，不累计重复帧。"""

import math
import time
from collections import deque
from threading import RLock
from statistics import median

DETECTORS = {}


def detector(name, label, after, cooldown):
    def register(fn):
        DETECTORS[name] = (fn, label, after, cooldown)
        return fn

    return register


@detector("lean", "持续倾斜", 15, 180)
def lean(p, objects, base):
    angle = p.get("angle")
    if angle is not None:
        return angle >= (base["angle"] + 15 if "angle" in base else 25)


@detector("down", "持续低头", 40, 240)
def down(p, objects, base):
    ratio = p.get("head_drop")
    if ratio is not None:
        return ratio < base.get("head_drop", 0.55) * 0.65


@detector("phone", "疑似持续使用手机", 600, 900)
def phone(p, objects, base):
    phones = [d for d in objects if d.get("name") == "手机" and d.get("box")]
    if not phones:
        return False
    pts = p.get("landmarks") or []
    wrists = [pts[i] for i in (9, 10) if len(pts) > i and pts[i][2] >= 0.45]
    if not wrists:
        return None
    for obj in phones:
        x, y, r, b = obj["box"]
        if any(
            math.hypot(u - (x + r) / 2, v - (y + b) / 2) < max(r - x, b - y)
            for u, v, _ in wrists
        ):
            return down(p, objects, base)
    return False


@detector("presence", "连续在桌前", 3600, 1800)
def presence(p, objects, base):
    return p.get("keypoints_visible", 0) >= 4


class Perception:
    def __init__(self, cfg):
        self.cfg = cfg
        self.enabled = cfg.get("enabled", True)
        self.lock = RLock()
        self.paused_until = 0
        self.active, self.last, self.count = {}, {}, {}
        self.stamp = self.last_notice = 0
        self.base, self.samples = {}, []
        self.calibrating = False
        self.history = deque(maxlen=8)
        self.state = {"presence": "unknown", "behaviors": {}}

    def calibrate(self):
        with self.lock:
            self.calibrating = True
            self.samples.clear()
            self.active.clear()

    def update(self, frame):
        with self.lock:
            ts = frame.get("ts", 0)
            if not ts or ts < self.stamp or ts - self.stamp > 2.5:
                self.active.clear()
                self.samples.clear()
            elif ts == self.stamp:
                return
            self.stamp = ts
            p = frame.get("pose") or {}
            seen = bool(p and p.get("present", True))
            if self.calibrating and seen:
                if any(p.get(k) is not None for k in ("angle", "head_drop")):
                    self.samples.append(p)
                if len(self.samples) >= 5:
                    self.base = {}
                    for k in ("angle", "head_drop"):
                        vals = [q[k] for q in self.samples if q.get(k) is not None]
                        if len(vals) >= 3:
                            self.base[k] = median(vals)
                    self.calibrating = False
            states = {}
            for name, (fn, label, after, cooldown) in DETECTORS.items():
                rule = self.cfg.get(name, {})
                try:
                    value = (
                        fn(p, frame.get("detections", []), self.base) if seen else None
                    )
                except (IndexError, ValueError, TypeError, KeyError):
                    value = None
                if value is True:
                    self.active.setdefault(name, ts)
                else:
                    self.active.pop(name, None)
                    if value is False or not seen:
                        self.count.pop(name, None)
                duration = int(ts - self.active.get(name, ts))
                states[name] = dict(
                    label=label,
                    active=value,
                    seconds=duration,
                    threshold=rule.get("after_s", after),
                )
                if value and duration == 0 and self.active[name] == ts:
                    self.history.append({"event": name, "ts": ts})
            self.state = dict(
                presence="present" if seen else ("absent" if ts else "unknown"),
                behaviors=states,
                calibrated=list(self.base),
                calibrating=self.calibrating,
                recent=list(self.history),
            )

    def due(self, now=None, reserve=False):
        now = time.time() if now is None else now
        with self.lock:
            if (
                not self.enabled
                or now < self.paused_until
                or self.calibrating
                or now - self.stamp > 2.5
            ):
                return []
            if reserve and now - self.last_notice < self.cfg.get("interval_s", 120):
                return []
            events = []
            for name, s in self.state["behaviors"].items():
                rule = self.cfg.get(name, {})
                if (
                    not s["active"]
                    or s["seconds"] < s["threshold"]
                    or not rule.get("enabled", True)
                ):
                    continue
                if reserve and (
                    now - self.last.get(name, 0)
                    < rule.get("cooldown_s", DETECTORS[name][3])
                    or self.count.get(name, 0) >= 3
                ):
                    continue
                events.append(name)
                if reserve:
                    self.last[name] = self.last_notice = now
                    self.count[name] = self.count.get(name, 0) + 1
            return events
