"""A4 纸自动检测：从一帧 RGB 图像里找 A4 纸的 4 个角点。

- 已知 A4 尺寸 29.7×21.0 cm；纯视觉找纸（白色/亮面四边形），不依赖深度。
- 依赖 OpenCV / numpy，但都在函数内部延迟导入：import 本模块不要求 numpy（CI 可跑）。
- 返回角点顺序 P0→P1→P2→P3 沿纸边绕一圈：P0→P1 是长边（x 正方向），
  P0→P3 是短边（y 正方向）；长边方向默认朝画面右方（长边接近竖直时朝画面上方）。
  （正式标定时 calibrate.fit_color_intrinsics 会按"P0 最远、P2 距相机最近、+x/+y 指向相机侧"重新整理。）
"""
from __future__ import annotations

import math

A4_LONG_CM = 29.7
A4_SHORT_CM = 21.0
A4_RATIO = A4_LONG_CM / A4_SHORT_CM          # ≈ 1.414


def _order_cyclic(pts):
    """按质心极角排序，返回沿纸边一圈的 4 点（图像坐标，y 向下）。"""
    cx = sum(float(p[0]) for p in pts) / 4.0
    cy = sum(float(p[1]) for p in pts) / 4.0
    return sorted(pts, key=lambda p: math.atan2(float(p[1]) - cy, float(p[0]) - cx))


def _dist(p, q):
    return math.hypot(float(p[0]) - float(q[0]), float(p[1]) - float(q[1]))


def order_paper_corners(pts):
    """把任意顺序的 4 个角点整理为 P0→P1→P2→P3。

    规则：P0→P1 取长边（x 正方向），方向朝画面右方；长边接近竖直时朝画面上方；
    P0→P3 取短边（y 正方向）。返回 [(u, v), ...] 4 个 float 元组。
    """
    if len(pts) != 4:
        raise ValueError("需要 4 个角点")
    cyc = _order_cyclic([(float(p[0]), float(p[1])) for p in pts])
    sides = [_dist(cyc[i], cyc[(i + 1) % 4]) for i in range(4)]
    # sides[0] 与 sides[2] 是一组对边，sides[1] 与 sides[3] 是另一组
    i = 0 if (sides[0] + sides[2]) >= (sides[1] + sides[3]) else 1
    p0, p1 = cyc[i], cyc[(i + 1) % 4]
    du, dv = p1[0] - p0[0], p1[1] - p0[1]
    flip = du < 0 or (abs(du) < 1e-9 and dv > 0)
    if flip:
        # 反向走但保持第一条边是那条长边：P0=cyc[i+1]、P1=cyc[i]
        order = [cyc[(i + 1) % 4], cyc[i], cyc[(i - 1) % 4], cyc[(i - 2) % 4]]
    else:
        order = [cyc[i], cyc[(i + 1) % 4], cyc[(i + 2) % 4], cyc[(i + 3) % 4]]
    return [(float(p[0]), float(p[1])) for p in order]


def _align_corners(ref, pts):
    """把一组角点对齐到另一组的顺序（允许循环移位 / 反向），返回代价与对齐后的点。"""
    best = None
    for seq in (pts, pts[::-1]):
        for k in range(len(seq)):
            cand = seq[k:] + seq[:k]
            cost = sum(_dist(ref[i], cand[i]) for i in range(len(ref)))
            if best is None or cost < best[0]:
                best = (cost, cand)
    return best[1]


def median_corners(corner_sets):
    """多帧检出的角点逐点取中位数（纯 Python，无 numpy）。

    输入若干组已按同一约定排好序的 4 角点；自动对齐每组顺序后取中位数，
    用来压低单帧抖动、手指/反光造成的偶发偏移。没有有效组返回 None。
    """
    good = [[(float(p[0]), float(p[1])) for p in s]
            for s in (corner_sets or []) if s is not None and len(s) == 4]
    if not good:
        return None
    ref = good[0]
    aligned = [ref] + [_align_corners(ref, s) for s in good[1:]]
    out = []
    n = len(aligned)
    for i in range(4):
        xs = sorted(p[i][0] for p in aligned)
        ys = sorted(p[i][1] for p in aligned)
        mid = n // 2
        if n % 2:
            mx, my = xs[mid], ys[mid]
        else:
            mx, my = 0.5 * (xs[mid - 1] + xs[mid]), 0.5 * (ys[mid - 1] + ys[mid])
        out.append((float(mx), float(my)))
    return out


def _candidate_masks(gray, cv2, np):
    """亮面阈值 + 边缘 + 自适应，多路候选，尽量覆盖白纸/白桌、背光、阴影等情形。"""
    blur = cv2.GaussianBlur(gray, (5, 5), 0)
    masks = []
    _, otsu = cv2.threshold(blur, 0, 255, cv2.THRESH_BINARY + cv2.THRESH_OTSU)
    masks.append(("otsu", otsu))
    for t in (90, 105, 120, 135, 150, 165, 180, 195, 210, 225):
        _, m = cv2.threshold(blur, t, 255, cv2.THRESH_BINARY)
        masks.append((f"thr{t}", m))
    # 纸与桌面都很白时，靠局部对比/边缘；CLAHE 后低阈值 Canny
    clahe = cv2.createCLAHE(clipLimit=5.0, tileGridSize=(8, 8))
    enhanced = clahe.apply(gray)
    eb = cv2.GaussianBlur(enhanced, (3, 3), 0)
    for lo, hi, tag in ((15, 45, "edge_clahe_lo"), (25, 70, "edge_clahe")):
        edges = cv2.dilate(cv2.Canny(eb, lo, hi), np.ones((3, 3), np.uint8), iterations=2)
        masks.append((tag, edges))
    for lo, hi, tag in ((25, 80, "edge_lo"), (40, 120, "edge")):
        edges2 = cv2.dilate(cv2.Canny(blur, lo, hi), np.ones((3, 3), np.uint8), iterations=2)
        masks.append((tag, edges2))
    for block, c in ((41, -3), (61, -5), (81, -8)):
        adaptive = cv2.adaptiveThreshold(blur, 255, cv2.ADAPTIVE_THRESH_MEAN_C,
                                         cv2.THRESH_BINARY, block, c)
        masks.append((f"adaptive{block}", adaptive))
    return masks


def _side_support(ordered, edge_mask):
    """四边形每条边上的采样点落在（膨胀后的）边缘图上的比例。

    返回 `(总支持率, 最小单边支持率)`：要求四条边整体有边、且不能有某条边完全没有边界，
    否则很容易把白桌面/手背+纸拼成的大四边形当成 A4。
    """
    per = []
    for i in range(4):
        (x0, y0), (x1, y1) = ordered[i], ordered[(i + 1) % 4]
        hits = 0
        total = 0
        for k in range(4, 20):
            t = k / 20.0
            x = int(round(x0 + (x1 - x0) * t))
            y = int(round(y0 + (y1 - y0) * t))
            if 0 <= y < edge_mask.shape[0] and 0 <= x < edge_mask.shape[1] and edge_mask[y, x] > 0:
                hits += 1
            total += 1
        per.append(hits / float(total) if total else 0.0)
    return (sum(per) / 4.0, min(per))


def _check_quad(quad, gray, h, w, min_area_frac, cv2, np, edges=None, side_support=None, bgr=None):
    """校验四边形：在画面内、凸、面积合适、长宽比接近 A4、内部够亮且是空白纸面。

    精度要求不高（灯光/指向范围大），宁可漏检（提示用户重新摆纸）也不要把桌面/手误检成纸。
    """
    ordered = order_paper_corners(quad)
    sides = [_dist(ordered[i], ordered[(i + 1) % 4]) for i in range(4)]
    long_side = (sides[0] + sides[2]) / 2.0
    short_side = (sides[1] + sides[3]) / 2.0
    if short_side < 1e-6:
        return None
    ratio = long_side / short_side
    # A4 理论 1.414，但强透视下 2D 边长比会接近 1（甚至反转），不能卡太死；
    # 0.75–2.0 之外基本不是一张纸（桌面/手臂拼出来的框）。
    if ratio < 0.75 or ratio > 2.0:
        return None
    for u, v in ordered:
        if u < 0 or v < 0 or u > w - 1 or v > h - 1:
            return None
    # 鞋带公式算面积（像素）
    area = abs(sum(ordered[i][0] * ordered[(i + 1) % 4][1]
                   - ordered[(i + 1) % 4][0] * ordered[i][1] for i in range(4))) / 2.0
    if area < min_area_frac * h * w or area > 0.65 * h * w:
        return None
    # 只在四边形内部（腐蚀掉边缘）统计，避免把框外的手/桌面算进去
    mask = np.zeros((h, w), np.uint8)
    cv2.fillPoly(mask, [np.array([(int(round(u)), int(round(v))) for u, v in ordered],
                                 dtype="int32")], 255)
    inner = cv2.erode(mask, np.ones((9, 9), np.uint8), iterations=1)
    sel = inner > 0
    if int(sel.sum()) < 100:
        return None
    vals = gray[sel]
    mean = float(vals.mean())
    std = float(vals.std())
    if mean < 110.0 or std > 40.0:          # 纸面整体亮、亮度比较均匀（手/阴影会拉高 std）
        return None
    if edges is not None:
        edge_frac = float((edges[sel] > 0).mean())
        if edge_frac > 0.04:                 # 空白纸内部几乎没有边缘/文字/花纹
            return None
    if bgr is not None:
        hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
        hs = hsv[sel]
        sat = float(hs[:, 1].mean())
        if sat > 90.0:
            return None
        skin = ((hs[:, 0] <= 25) & (hs[:, 1] >= 50) & (hs[:, 1] <= 220) & (hs[:, 2] >= 60))
        if float(skin.mean()) > 0.15:         # 纸面内部出现较多肤色（手在纸上）→ 不是空白纸
            return None
    if side_support is None:
        support, min_side = (0.5, 0.5) if edges is None else _side_support(ordered, edges)
    elif isinstance(side_support, (tuple, list)):
        support, min_side = float(side_support[0]), float(side_support[1])
    else:
        support, min_side = float(side_support), float(side_support)
    # 四条边整体要有足够边缘支持，且每条边都要有边界（拒绝"桌面+手"拼出来的大框）
    if edges is not None and (support < 0.35 or min_side < 0.12):
        return None
    score = area * (1.0 - min(abs(ratio - A4_RATIO), 0.8) * 0.5) * (0.5 + 0.5 * min(1.0, support))
    return score, ordered


def detect_a4_candidates(image, *, min_area_frac: float = 0.01, limit: int = 8):
    """返回所有通过校验的 A4 四边形候选，按得分从高到低：[ (score, corners, source), ... ]。

    给上层（如 calib_T）用深度平面信息进一步筛掉笔记本屏幕这类"白矩形"误检。
    """
    import cv2
    import numpy as np

    if image is None or getattr(image, "ndim", 0) != 3 or image.shape[2] != 3:
        raise ValueError("detect_a4 需要一张 3 通道 BGR 图")
    h, w = image.shape[:2]
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    kernel = np.ones((5, 5), np.uint8)
    gray_edges = cv2.Canny(gray, 40, 120)
    edge_support_mask = cv2.dilate(gray_edges, np.ones((5, 5), np.uint8), iterations=1)
    found = []
    for name, mask in _candidate_masks(gray, cv2, np):
        m = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel, iterations=2)
        contours, _ = cv2.findContours(m, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        for c in contours:
            raw_area = cv2.contourArea(c)
            if raw_area < min_area_frac * h * w * 0.5:
                continue
            peri = cv2.arcLength(c, True)
            if peri <= 1e-6:
                continue
            quads = []
            for eps in (0.01, 0.015, 0.02, 0.03):
                ap = cv2.approxPolyDP(c, eps * peri, True)
                if len(ap) == 4 and cv2.isContourConvex(ap):
                    quads.append([(float(p[0][0]), float(p[0][1])) for p in ap])
            # 不再用凸包兜底：手/桌面和纸连在一起时凸包会把它们一起框进来（误检主因）
            for quad in quads:
                ordered = order_paper_corners(quad)
                support = _side_support(ordered, edge_support_mask)
                checked = _check_quad(quad, gray, h, w, min_area_frac, cv2, np,
                                      gray_edges, side_support=support, bgr=image)
                if checked is None:
                    continue
                score, ord_pts = checked
                score *= 0.5 + 0.5 * support[0]
                # 去重：与已有候选四角都近似的忽略
                dup = False
                for old in found:
                    if all(_dist(a, b) < 8.0 for a, b in zip(old[1], ord_pts)):
                        dup = True
                        if score > old[0]:
                            old[0] = score
                            old[2] = name
                        break
                if not dup:
                    found.append([float(score), ord_pts, name])
    found.sort(key=lambda t: t[0], reverse=True)
    return [(float(s), p, n) for s, p, n in found[:limit]]


def detect_a4(image, *, min_area_frac: float = 0.01, debug: bool = False):
    """在 BGR 图像里找 A4 纸的 4 个角点；找不到返回 None。

    返回 `[(u, v) * 4]`，顺序为 P0→P1→P2→P3（P0→P1 长边 = x+，P0→P3 短边 = y+）。
    """
    cands = detect_a4_candidates(image, min_area_frac=min_area_frac, limit=1)
    if not cands:
        if debug:
            print("[detect] 没找到 A4 四边形候选")
        return None
    if debug:
        print(f"[detect] 来源={cands[0][2]} score={cands[0][0]:.0f} corners={cands[0][1]}")
    return cands[0][1]


__all__ = ["A4_LONG_CM", "A4_SHORT_CM", "A4_RATIO",
           "order_paper_corners", "median_corners", "detect_a4"]


if __name__ == "__main__":
    # 直接运行本文件时：对一张图片跑一次自动找纸，打印 4 个角点
    # 用法：python lamp_host/vision/paper_detect.py <图片路径>
    import sys
    from pathlib import Path

    if len(sys.argv) < 2:
        print(__doc__)
        print("用法: python lamp_host/vision/paper_detect.py <图片路径>")
        raise SystemExit(0)
    image_path = Path(sys.argv[1])
    import cv2
    import numpy as _np

    data = _np.fromfile(str(image_path), dtype=_np.uint8)
    img = cv2.imdecode(data, cv2.IMREAD_COLOR)
    if img is None:
        print(f"[错误] 图片读不出来：{image_path}")
        raise SystemExit(1)
    corners = detect_a4(img, debug=True)
    if corners is None:
        print("没找到 A4 纸（换张边界更清楚的图试试）")
        raise SystemExit(2)
    print("找到 A4 纸，角点顺序 P0→P1 长边=x+，P0→P3 短边=y+：")
    for i, (u, v) in enumerate(corners):
        print(f"  P{i} = ({u:.1f}, {v:.1f})")
