"""单次标定内的桌面物品记忆。只向照射和面板提供历史，不伪造实时检测。"""
from collections import Counter
from dataclasses import dataclass, field
from math import dist, isfinite
from statistics import median
from uuid import uuid4

from .track import iou

TTL = {"显示器": 60, "屏幕": 60, "monitor": 60, "tv": 60,
       "键盘": 30, "keyboard": 30, "笔记本": 30, "笔记本电脑": 30, "laptop": 30,
       "书": 15, "书本": 15, "book": 15, "杯子": 8, "水杯": 8, "cup": 8,
       "瓶子": 8, "bottle": 8, "鼠标": 5, "mouse": 5, "手机": 3, "cell phone": 3}
EXCLUDED = {"人", "手", "手部", "person", "hand", "人体", "人脸", "face"}


def point(d):
    xyz = tuple(d.get(k) for k in "xyz")
    if (d.get("valid") is True and d.get("mode") == "depth"
            and d.get("frame") == "desk" and d.get("unit") == "cm"
            and d.get("n_points", 0) >= 30
            and all(type(x) in (int, float) and isfinite(x) for x in xyz)):
        return xyz


def coherent_motion(trail):
    """三次不同观测连续同向，且中间点未明显偏离轨迹。"""
    if len(trail) != 3:
        return False
    (ta, a), (tb, b), (tc, c) = trail
    if not ta < tb < tc or tc-ta >= .65 or dist(a,b) > 7 or dist(b,c) > 7:
        return False
    if sum((y-x)*(z-y) for x,y,z in zip(a,b,c)) <= 0:
        return False
    return dist(b, tuple((x+z)/2 for x,z in zip(a,c))) <= 1.8


@dataclass
class Track:
    uid: str
    name: str
    ttl: float
    seen: float
    box: list
    xyz: tuple | None = None
    measured: float = 0
    samples: list = field(default_factory=list)
    points: int = 0
    depth_mm: float | None = None
    empty_frames: int = 0
    moving: bool = False
    size_cm: float | None = None
    trail: list = field(default_factory=list)
    previous: tuple | None = None
    direction: tuple | None = None

    def observe(self, d, now, probe):
        self.seen = now
        self.empty_frames = 0
        xyz = point(d)
        if xyz is None:
            self.trail.clear()
            if iou(self.box, d["box"]) < .35:
                self.moving = True
            self.samples.clear()
            return
        self.trail = [(t, p) for t, p in self.trail[-2:] if now-t < .65]
        self.trail.append((now, xyz))
        self.points = d["n_points"]
        size = d.get("size_cm")
        if size and 1 <= size <= 120:
            self.size_cm = .75*self.size_cm + .25*size if self.size_cm else size
        self.box = d["box"]
        # 连续两段同向位移也算移动，避免每帧只挪几厘米时始终追着旧位置。
        if self.previous is not None:
            step = tuple(a-b for a, b in zip(xyz, self.previous))
            if self.direction and sum(a*b for a, b in zip(step, self.direction)) > 2.25:
                self.moving = True
            self.direction = step
        self.previous = xyz
        delta = dist(self.xyz, xyz) if self.xyz else 0
        if self.xyz and delta > 5:
            self.moving = True
        if not self.xyz or self.moving:
            # 大跳变需要三个紧邻样本；单帧异常后回到原点可立即恢复。
            if self.xyz and delta < 1:
                self.moving = False
            else:
                self.samples = [(t, p) for t, p in self.samples if now-t <= 1.5]
                if any(dist(xyz, p) > 2.5 for _, p in self.samples):
                    self.samples.clear()
                self.samples.append((now, xyz))
                if len(self.samples) < 3:
                    return
                self.xyz = tuple(median(axis) for axis in zip(*(p for _, p in self.samples)))
                self.moving = False
        elif delta >= 1:
            self.xyz = tuple(a + .45*(b-a) for a, b in zip(self.xyz, xyz))
        self.samples.clear()
        self.measured = now
        self.depth_mm = probe(self.box)

    def missing(self, probe):
        self.trail.clear()
        self.previous = self.direction = None
        # 旧框中心露出更远的背景才计为移走；遮挡、缺深度均不算。
        z = probe(self.box) if self.depth_mm is not None else None
        self.empty_frames = self.empty_frames + 1 if z and z > self.depth_mm + 40 else 0

    def velocity_point(self):
        """仅供跟踪任务使用。连续三帧方向一致，拒绝孤立跳点。"""
        if self.moving and coherent_motion(self.trail):
            return self.trail[-1][1]
        return None

    def export(self, now):
        age = now - self.seen
        since = now - self.measured if self.xyz else 0
        if self.moving:
            state = "moving"
        elif not self.xyz:
            state = "new"
        elif since == 0:
            state = "stable"
        elif age == 0:
            state = "depth_lost"
        else:
            state = "missing" if age <= 3 else "occluded"
        usable = bool(self.xyz and not self.moving and since < self.ttl)
        return dict(id=self.uid, name=self.name, status=state, age_s=round(age, 2),
                    size_cm=self.size_cm, motion_xyz=self.velocity_point(),
                    coord_age_s=round(since, 2) if self.xyz else None, ttl_s=self.ttl,
                    frame="desk", unit="cm", mode="depth", valid=usable, stable=usable,
                    n_points=self.points, **dict(zip("xyz", [round(v, 1) for v in self.xyz]
                                                    if usable else [None]*3)))


class DeskMemory:
    def __init__(self, ttl=None):
        self.ttl = {**TTL, **(ttl or {})}
        self.reset()

    def reset(self):
        self.session = uuid4().hex[:12]
        self.seq = 0
        self.tracks = []
        self.last = None

    def update(self, rows, now, probe=lambda box: None):
        if self.last is not None and not 0 <= now-self.last <= 2.5:
            self.reset()
        self.last = now
        rows = [d for d in rows if d["name"].lower() not in EXCLUDED and d.get("box")]
        self.tracks = [t for t in self.tracks if now-t.seen < (t.ttl if t.xyz else 1.5)]
        old = Counter(t.name for t in self.tracks)
        new = Counter(d["name"] for d in rows)
        pairs = []
        for i, t in enumerate(self.tracks):
            for j, d in enumerate(rows):
                if t.name != d["name"]:
                    continue
                overlap = iou(t.box, d["box"])
                xyz = point(d)
                gap = dist(t.xyz, xyz) if t.xyz and xyz else float("inf")
                # 同类多件时不按名称猜测身份。单件连续移动可跨越不重叠的框。
                if (overlap >= .2 or gap <= 5 or
                        (old[t.name] == new[t.name] == 1 and now-t.seen <= 1 and xyz)):
                    pairs.append((overlap + max(0, 1-gap/6), i, j))
        matched, used = set(), set()
        for _, i, j in sorted(pairs, reverse=True):
            if i not in matched and j not in used:
                self.tracks[i].observe(rows[j], now, probe)
                matched.add(i)
                used.add(j)
        keep = []
        for i, t in enumerate(self.tracks):
            if i not in matched:
                t.missing(probe)
                if (t.empty_frames >= 3 or (not t.xyz and now-t.seen > .5) or
                        (old[t.name] == 1 and new[t.name] == 1)):
                    continue
            keep.append(t)
        self.tracks = keep
        for j, d in enumerate(rows):
            if j in used:
                continue
            self.seq += 1
            name = d["name"]
            t = Track(f"{self.session}-{self.seq}", name,
                      float(self.ttl.get(name.lower(), 5)), now, d["box"])
            t.observe(d, now, probe)
            self.tracks.append(t)
        return [t.export(now) for t in self.tracks if t.xyz or t.seen == now]
