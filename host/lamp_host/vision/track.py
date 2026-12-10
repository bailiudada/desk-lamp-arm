"""极简在线跟踪：给检测框一个**稳定 id**，为「这盏灯归谁/在跟什么」打底。

视觉要输出的 JSON 里，物品没有 id 就没法表达「同一个杯子」和「杯子被挪走了」，
后面的归属、跟随（书 vs 焊板）都依赖它。这里不引入 ByteTrack/ReID：
桌面物品移动慢、遮挡少，IoU 贪心匹配 + 几帧容错就够了，也不增加依赖。
"""
from __future__ import annotations

from dataclasses import dataclass


def iou(a: tuple[float, float, float, float],
        b: tuple[float, float, float, float]) -> float:
    """两个 (x1, y1, x2, y2) 框的交并比，0~1。"""
    ax1, ay1, ax2, ay2 = a
    bx1, by1, bx2, by2 = b
    ix1, iy1 = max(ax1, bx1), max(ay1, by1)
    ix2, iy2 = min(ax2, bx2), min(ay2, by2)
    iw, ih = max(0.0, ix2 - ix1), max(0.0, iy2 - iy1)
    inter = iw * ih
    if inter <= 0:
        return 0.0
    area_a = max(0.0, ax2 - ax1) * max(0.0, ay2 - ay1)
    area_b = max(0.0, bx2 - bx1) * max(0.0, by2 - by1)
    union = area_a + area_b - inter
    return inter / union if union > 0 else 0.0


@dataclass
class _Track:
    id: int
    box: tuple[float, float, float, float]
    name: str
    missed: int = 0


class BoxTracker:
    """IoU 贪心匹配。

    ``update`` 传入 ``[(box, name), ...]``，返回同样长度的 id 列表。
    匹配不上（新物品）就分配新 id；连续 ``max_missed`` 帧没匹配到就回收。
    同名物品重叠时靠 IoU 分辨，不靠类别。
    """

    def __init__(self, iou_thr: float = 0.3, max_missed: int = 15):
        self.iou_thr = float(iou_thr)
        self.max_missed = int(max_missed)
        self._tracks: list[_Track] = []
        self._next_id = 1

    def update(self, items: list[tuple[tuple[float, float, float, float], str]]
               ) -> list[int]:
        ids = [-1] * len(items)
        pairs: list[tuple[float, int, int]] = []
        for ti, tr in enumerate(self._tracks):
            for di, (box, _name) in enumerate(items):
                score = iou(tr.box, box)
                if score >= self.iou_thr:
                    pairs.append((score, ti, di))
        pairs.sort(reverse=True)

        used_t: set[int] = set()
        used_d: set[int] = set()
        for _score, ti, di in pairs:
            if ti in used_t or di in used_d:
                continue
            tr = self._tracks[ti]
            box, name = items[di]
            tr.box, tr.name, tr.missed = box, name, 0
            ids[di] = tr.id
            used_t.add(ti)
            used_d.add(di)

        for ti, tr in enumerate(self._tracks):
            if ti not in used_t:
                tr.missed += 1
        self._tracks = [t for t in self._tracks if t.missed <= self.max_missed]

        for di in range(len(items)):
            if ids[di] != -1:
                continue
            box, name = items[di]
            ids[di] = self._next_id
            self._tracks.append(_Track(id=self._next_id, box=box, name=name))
            self._next_id += 1
        return ids

    def reset(self) -> None:
        self._tracks.clear()
        self._next_id = 1
