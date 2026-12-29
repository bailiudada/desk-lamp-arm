"""把检测框、17 点姿态骨架和状态 HUD 画到视频帧上，再编码成 JPEG。

为什么用 Pillow 而不是 cv2.putText
--------------------------------
``cv2.putText`` 只认 ASCII，检测出来的物品名是「杯子」「键盘」，画上去是问号。
Pillow 直接调 Windows 自带的微软雅黑，中文标签、角度、状态都能正常显示。
10fps / 960px 宽的量级，PIL 绘制开销可以接受。

坐标系
------
视觉侧送的 ``box`` / ``landmarks`` 是**参考帧像素**（默认与当前帧同尺寸）。
如果两者尺寸不同（例如视觉跑 640×360、面板拉 1080p），用 ``frame`` 字段换算，
不要在上游改坐标——``pixel_to_desk`` 是坐标的唯一出处。
"""
from __future__ import annotations

import os
from datetime import datetime
from pathlib import Path

import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFont

# COCO-17 骨架连接（MediaPipe Pose 可映射到同一套点序）
COCO_EDGES = (
    (5, 7), (7, 9), (6, 8), (8, 10),          # 手臂
    (5, 6), (5, 11), (6, 12), (11, 12),       # 肩、髋
    (11, 13), (13, 15), (12, 14), (14, 16),   # 腿
    (0, 1), (0, 2), (1, 3), (2, 4),           # 脸
)
COCO_NAMES = ("鼻", "左眼", "右眼", "左耳", "右耳", "左肩", "右肩", "左肘",
              "右肘", "左腕", "右腕", "左髋", "右髋", "左膝", "右膝", "左踝", "右踝")

# 检测框配色：与深色画面反差足够，且色盲友好度尚可
_BOX_COLORS = ((88, 194, 255), (126, 231, 135), (240, 180, 41),
               (255, 138, 128), (188, 140, 255), (121, 214, 200))

_CYAN = (88, 194, 255)
_GREEN = (110, 231, 141)
_AMBER = (245, 184, 61)
_RED = (255, 107, 107)
_WHITE = (235, 243, 250)
_MUTED = (154, 171, 187)
_BG = (9, 13, 18)

_FONT_FILES = ("msyh.ttc", "msyhbd.ttc", "simhei.ttf", "Deng.ttf", "simsun.ttc",
               "NotoSansCJK-Regular.ttc", "DejaVuSans.ttf")


def _find_font(bold: bool = False) -> str | None:
    """按优先级找中文字体。找不到返回 None，调用方退到 PIL 默认字体。"""
    windir = Path(os.environ.get("WINDIR", r"C:\Windows"))
    candidates = []
    if bold:
        candidates += [windir / "Fonts" / "msyhbd.ttc", windir / "Fonts" / "simhei.ttf"]
    candidates += [windir / "Fonts" / n for n in _FONT_FILES]
    candidates += [Path("/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf"),
                   Path("/System/Library/Fonts/PingFang.ttc")]
    for p in candidates:
        try:
            if p.is_file():
                return str(p)
        except OSError:
            continue
    return None


class OverlayRenderer:
    """无状态绘制器（字体缓存除外），可被视频线程反复调用。"""

    def __init__(self, max_width: int = 960, jpeg_quality: int = 70,
                 show_hud: bool = True):
        self.max_width = max(320, int(max_width))
        self.jpeg_quality = max(30, min(95, int(jpeg_quality)))
        self.show_hud = bool(show_hud)
        self._fonts: dict[tuple[int, bool], ImageFont.FreeTypeFont] = {}
        self._font_path = _find_font(False)
        self._font_path_bold = _find_font(True) or self._font_path

    # ------------------------------------------------------------ 字体
    def font(self, size: int, bold: bool = False):
        key = (int(size), bool(bold))
        if key not in self._fonts:
            path = self._font_path_bold if bold else self._font_path
            try:
                self._fonts[key] = (ImageFont.truetype(path, int(size))
                                    if path else ImageFont.load_default())
            except OSError:
                self._fonts[key] = ImageFont.load_default()
        return self._fonts[key]

    @staticmethod
    def _text_wh(draw: ImageDraw.ImageDraw, text: str, font) -> tuple[int, int]:
        box = draw.textbbox((0, 0), text, font=font)
        return max(0, box[2] - box[0]), max(0, box[3] - box[1])

    @staticmethod
    def _fit(text: str, limit: int = 28) -> str:
        text = str(text or "")
        return text if len(text) <= limit else text[: limit - 1] + "…"

    # ------------------------------------------------------------ 主入口
    def annotate(self, frame: np.ndarray, overlay: dict | None,
                 info: dict | None = None) -> bytes:
        """返回 JPEG bytes。``frame`` 是 BGR ndarray。"""
        info = info or {}
        h, w = frame.shape[:2]
        scale = 1.0
        if w > self.max_width:
            scale = self.max_width / float(w)
            frame = cv2.resize(frame, (self.max_width, max(2, int(round(h * scale)))),
                               interpolation=cv2.INTER_AREA)
        h, w = frame.shape[:2]

        rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
        base = Image.fromarray(rgb)
        shade = Image.new("RGBA", (w, h), (0, 0, 0, 0))
        sd = ImageDraw.Draw(shade)

        texts: list[tuple[tuple[int, int], str, object, tuple, str]] = []
        self._draw_chrome(base, shade, sd, texts, info, w, h)

        # 参考帧 -> 当前画面
        ref_w = ref_h = 0
        if overlay and overlay.get("frame"):
            ref_w = int(overlay["frame"].get("width") or 0)
            ref_h = int(overlay["frame"].get("height") or 0)
        sx = (w / ref_w) if ref_w > 0 else 1.0
        sy = (h / ref_h) if ref_h > 0 else 1.0

        if overlay:
            origin = overlay.get("origin")
            if origin:
                self._draw_origin(sd, texts, origin, sx, sy, w, h,
                                  float(overlay.get("age_s") or 0.0))
            self._draw_detections(sd, texts, overlay.get("detections") or [], sx, sy, w, h)
            self._draw_pose(shade, sd, texts, overlay.get("pose"), sx, sy, w, h)
        else:
            self._draw_overlay_hint(shade, sd, texts, info, w, h)

        base = Image.alpha_composite(base.convert("RGBA"), shade).convert("RGB")
        draw = ImageDraw.Draw(base)
        for xy, text, font, fill, anchor in texts:
            draw.text(xy, text, font=font, fill=fill, anchor=anchor)

        bgr = np.asarray(base)[:, :, ::-1].copy()
        ok, buf = cv2.imencode(".jpg", bgr,
                               [int(cv2.IMWRITE_JPEG_QUALITY), self.jpeg_quality])
        return buf.tobytes() if ok else b""

    # ------------------------------------------------------------ HUD
    def _draw_chrome(self, base: Image.Image, shade: Image.Image,
                     sd: ImageDraw.ImageDraw, texts: list, info: dict,
                     w: int, h: int) -> None:
        if not self.show_hud:
            return
        # 子码流只有 640 宽时，徽标和右侧信息会打架：这里按宽度收紧
        compact = w < 820
        f_title = self.font(13 if compact else 15, True)
        f_label = self.font(11 if compact else 12)
        f_small = self.font(10 if compact else 11)
        online = bool(info.get("device_online"))
        fps = float(info.get("fps") or 0.0)
        now = info.get("now") or datetime.now()

        # 顶部状态条
        sd.rectangle((0, 0, w, 36), fill=(7, 12, 18, 242))
        sd.rectangle((0, 35, w, 37), fill=(*_CYAN, 150))
        texts.append(((14, 18), "小灯 · 实时调试画面", f_title, _WHITE, "lm"))

        # 设备徽标
        dot = _GREEN if online else _RED
        bx = 174 if compact else 210
        bw = 74 if compact else 84
        sd.rounded_rectangle((bx, 9, bx + bw, 28), radius=9, fill=(*dot, 34),
                             outline=(*dot, 120), width=1)
        sd.ellipse((bx + 9, 16, bx + 16, 23), fill=(*dot, 255))
        texts.append(((bx + 22, 18), "设备在线" if online else "设备离线",
                      f_label, dot, "lm"))

        mode = str(info.get("mode") or "—")
        mx = bx + bw + 8
        mw = 74 if compact else 82
        sd.rounded_rectangle((mx, 9, mx + mw, 28), radius=9,
                             fill=(255, 255, 255, 18), outline=(255, 255, 255, 45))
        texts.append(((mx + 9, 18), f"模式 {mode}", f_label, _MUTED, "lm"))

        vision = info.get("vision_count")
        if vision is not None and not compact:
            vx = mx + mw + 8
            sd.rounded_rectangle((vx, 9, vx + 86, 28), radius=9,
                                 fill=(255, 255, 255, 18), outline=(255, 255, 255, 45))
            texts.append(((vx + 9, 18), f"视觉 {vision}", f_label, _MUTED, "lm"))

        # 右侧：时间 / 帧率 / 分辨率（紧凑模式只留时分秒和帧率）
        if compact:
            right = f"{now.strftime('%H:%M:%S')}  {fps:4.1f}fps"
        else:
            right = (f"{now.strftime('%Y-%m-%d %H:%M:%S')}   "
                     f"{fps:4.1f} fps   {w}×{h}")
        tw, _ = self._text_wh(sd, right, f_small)
        texts.append(((w - 14 - tw, 18), right, f_small, _MUTED, "lm"))

        # 底部信息条
        sd.rectangle((0, h - 34, w, h), fill=(7, 12, 18, 242))
        sd.rectangle((0, h - 35, w, h - 34), fill=(*_CYAN, 110))
        light = info.get("light") or "—"
        pose = info.get("pose") or "—"
        event = info.get("last_event") or "暂无事件"
        texts.append(((14, h - 17), f"灯光 {light}", f_label, _WHITE, "lm"))
        texts.append(((150, h - 17), f"灯头 {pose}", f_label, _WHITE, "lm"))
        ev_color = _AMBER if event != "暂无事件" else _MUTED
        ev = "最近事件 " + self._fit(event, 30)
        tw, _ = self._text_wh(sd, ev, f_small)
        texts.append(((w - 14 - tw, h - 17), ev, f_small, ev_color, "lm"))

        # 水印
        texts.append(((w - 14, h - 44), "S04 · lamp panel", self.font(10), (120, 140, 155, 200), "rs"))

    def _draw_overlay_hint(self, shade: Image.Image, sd: ImageDraw.ImageDraw,
                           texts: list, info: dict, w: int, h: int) -> None:
        age = info.get("overlay_age")
        if age is None:
            text = "视觉未接入 · 检测框 / 姿态骨架等待 S02 数据"
            color = _MUTED
        else:
            text = f"视觉数据已过期 {age:.1f}s · 检查 S02 检测线程"
            color = _AMBER
        f = self.font(12)
        tw, _ = self._text_wh(sd, text, f)
        x0 = 14
        sd.rounded_rectangle((x0, 45, x0 + tw + 22, 69), radius=8,
                             fill=(*color, 30), outline=(*color, 110), width=1)
        texts.append(((x0 + 11, 57), text, f, color, "lm"))

    # ------------------------------------------------------------ 原点 / 坐标轴
    def _draw_origin(self, sd: ImageDraw.ImageDraw, texts: list,
                     origin: dict, sx: float, sy: float, w: int, h: int,
                     age: float = 0.0) -> None:
        """把桌面系原点 (0,0,0) 与 X/Y/Z 三轴投影画在画面上（半透明，不抢检测框）。"""
        def pt(v):
            try:
                return (float(v[0]) * sx, float(v[1]) * sy)
            except (TypeError, ValueError, IndexError):
                return None

        o = pt(origin.get("origin"))
        axes = (("x", "X/+x 前", _RED), ("y", "Y/+y 左", _GREEN), ("z", "Z/+z 上", _CYAN))
        if o is None:
            return
        ox, oy = o
        # 原点附近画半透明圆，三轴用带箭头的线段
        sd.ellipse((ox - 7, oy - 7, ox + 7, oy + 7), fill=(*_AMBER, 70),
                   outline=(*_AMBER, 235), width=2)
        sd.line((ox - 12, oy, ox + 12, oy), fill=(*_AMBER, 180), width=1)
        sd.line((ox, oy - 12, ox, oy + 12), fill=(*_AMBER, 180), width=1)
        for key, label, color in axes:
            p = pt(origin.get(key))
            if p is None:
                continue
            px, py = p
            sd.line((ox, oy, px, py), fill=(*color, 235), width=3)
            # 箭头尖：沿轴向的两个小翼
            dx, dy = px - ox, py - oy
            length = max(1e-3, (dx * dx + dy * dy) ** 0.5)
            ux, uy = dx / length, dy / length
            for wing in (1, -1):
                wx = ux * 10 - wing * uy * 5
                wy = uy * 10 + wing * ux * 5
                sd.line((px, py, px - wx, py - wy), fill=(*color, 235), width=3)
            lf = self.font(11, True)
            tx, ty = px + ux * 8, py + uy * 8
            tw, th = self._text_wh(sd, label, lf)
            tx = max(4, min(w - tw - 6, tx - (tw if ux < 0 else 0)))
            ty = max(40, min(h - 40, ty - th / 2))
            sd.rounded_rectangle((tx - 3, ty - 1, tx + tw + 3, ty + th + 3), radius=4,
                                 fill=(7, 12, 18, 190))
            texts.append(((tx, ty), label, lf, color, "la"))

        lf = self.font(11)
        lbl = str(origin.get("label") or "原点")
        tw, th = self._text_wh(sd, lbl, lf)
        lx = max(4, min(w - tw - 12, ox - tw / 2))
        ly = max(40, oy + 12)
        if ly + th + 8 > h - 44:
            ly = max(40, oy - th - 16)
        sd.rounded_rectangle((lx - 4, ly - 2, lx + tw + 4, ly + th + 4), radius=5,
                             fill=(7, 12, 18, 205), outline=(*_AMBER, 190), width=1)
        texts.append(((lx, ly), lbl, lf, _AMBER, "la"))

    # ------------------------------------------------------------ 检测框
    def _draw_detections(self, sd: ImageDraw.ImageDraw, texts: list,
                         detections: list[dict], sx: float, sy: float,
                         w: int, h: int) -> None:
        f_name = self.font(13, True)
        f_meta = self.font(11)
        for i, det in enumerate(detections[:25]):
            box = det.get("box")
            if not box:
                continue
            x1 = max(0, min(w - 1, int(round(box[0] * sx))))
            y1 = max(0, min(h - 1, int(round(box[1] * sy))))
            x2 = max(0, min(w - 1, int(round(box[2] * sx))))
            y2 = max(0, min(h - 1, int(round(box[3] * sy))))
            if x2 - x1 < 4 or y2 - y1 < 4:
                continue
            color = _BOX_COLORS[i % len(_BOX_COLORS)]
            sd.rectangle((x1, y1, x2, y2), outline=(*color, 230), width=2)
            # 四角加粗，远看也能定位
            for (cx, cy, dx, dy) in ((x1, y1, 1, 1), (x2, y1, -1, 1),
                                     (x1, y2, 1, -1), (x2, y2, -1, -1)):
                sd.line((cx, cy, cx + dx * 12, cy), fill=(*color, 255), width=3)
                sd.line((cx, cy, cx, cy + dy * 12), fill=(*color, 255), width=3)

            name = self._fit(det.get("name", "?"), 18)
            conf = float(det.get("conf", 0.0))
            line1 = f"{name}  {conf * 100:.0f}%"
            valid = det.get("valid")
            x, y, z = det.get("x"), det.get("y"), det.get("z")
            if valid is False or x is None or y is None:
                line2 = "无有效坐标 · " + str(det.get("reason") or "no_depth")
            else:
                try:
                    line2 = "坐标 (%.1f, %.1f, %.1f) cm" % (float(x), float(y), float(z))
                except (TypeError, ValueError):
                    line2 = "无有效坐标"
                if det.get("stable") is True:
                    line2 += " · 稳定"
                elif det.get("stable") is False:
                    line2 += " · 采样中"
            tw1, th1 = self._text_wh(sd, line1, f_name)
            tw2, th2 = self._text_wh(sd, line2, f_meta)
            bw = max(tw1, tw2) + 14
            bh = th1 + th2 + 10
            bx = min(max(4, x1), max(4, w - bw - 4))
            by = y1 - bh - 4 if y1 - bh - 4 > 40 else y1 + 4
            sd.rounded_rectangle((bx, by, bx + bw, by + bh), radius=6,
                                 fill=(7, 12, 18, 220), outline=(*color, 180), width=1)
            texts.append(((bx + 7, by + 5), line1, f_name, color, "la"))
            texts.append(((bx + 7, by + 5 + th1 + 3), line2, f_meta, _MUTED, "la"))

    # ------------------------------------------------------------ 骨架
    def _draw_pose(self, shade: Image.Image, sd: ImageDraw.ImageDraw, texts: list,
                   pose: dict | None, sx: float, sy: float, w: int, h: int) -> None:
        if not pose:
            return
        pts_raw = pose.get("landmarks") or []
        pts: list[tuple[float, float, float]] = []
        for p in pts_raw[:17]:
            try:
                pts.append((float(p[0]) * sx, float(p[1]) * sy,
                            float(p[2]) if len(p) > 2 else 1.0))
            except (TypeError, ValueError, IndexError):
                pts.append((0.0, 0.0, 0.0))

        hunched = str(pose.get("status", "")).lower() in ("hunch", "hunched")
        try:
            hunched = hunched or float(pose.get("angle") or 0) >= 25.0
        except (TypeError, ValueError):
            pass
        color = _RED if hunched else _CYAN

        # 先画半透明连线，避免盖住检测框
        for a, b in COCO_EDGES:
            if a >= len(pts) or b >= len(pts):
                continue
            if pts[a][2] < 0.25 or pts[b][2] < 0.25:
                continue
            sd.line((pts[a][0], pts[a][1], pts[b][0], pts[b][1]),
                    fill=(*color, 210), width=3)

        for i, (px, py, vis) in enumerate(pts):
            if vis < 0.25:
                continue
            r = 4 if i in (0, 5, 6, 11, 12) else 3
            sd.ellipse((px - r, py - r, px + r, py + r), fill=(*color, 255),
                       outline=(255, 255, 255, 180), width=1)

        face, pixel = pose.get("face_desk"), pose.get("face_px")
        if face and pixel:
            px, py = pixel[0] * sx, pixel[1] * sy
            label_face = "脸部 (%g, %g, %g) cm" % (face["x"], face["y"], face["z"])
            font_face = self.font(12, True)
            tw_face, _ = self._text_wh(sd, label_face, font_face)
            if 0 <= px < w and 0 <= py < h:
                sd.ellipse((px-5, py-5, px+5, py+5), outline=(*color, 255), width=2)
                tx = max(4, min(w-tw_face-4, int(px+8)))
                texts.append(((tx, max(22, int(py-18))), label_face, font_face, color, "la"))

        angle = pose.get("angle")
        try:
            label = f"前倾 {float(angle):.0f}°" if angle is not None else "骨架"
        except (TypeError, ValueError):
            label = "骨架"
        if hunched:
            label += " · 驼背"
        f = self.font(12, True)
        tw, th = self._text_wh(sd, label, f)
        # 标在左肩上方；没有肩点时放左上角
        ax = ay = None
        if len(pts) > 5 and pts[5][2] > 0.25:
            ax, ay = pts[5][0], pts[5][1]
        bx = int(ax - 4) if ax is not None else 14
        by = int(ay - 34) if ay is not None else 80
        bx = max(4, min(w - tw - 18, bx))
        by = max(42, min(h - 70, by))
        sd.rounded_rectangle((bx, by, bx + tw + 14, by + th + 8), radius=6,
                             fill=(*color, 48), outline=(*color, 200), width=1)
        texts.append(((bx + 7, by + 4), label, f, color, "la"))

    # ------------------------------------------------------------ 占位画面
    def placeholder(self, title: str = "摄像头离线",
                    detail: str = "等待 RTSP 视频流",
                    hint: str = "", size: tuple[int, int] | None = None) -> bytes:
        """没有画面时也要推一张图，浏览器才不会一直转圈。"""
        if size is None:
            scale = min(1.0, self.max_width / 960.0)
            size = (max(320, int(960 * scale)), max(180, int(540 * scale)))
        w, h = size
        img = Image.new("RGB", (w, h), _BG)
        d = ImageDraw.Draw(img)
        for x in range(0, w, 48):
            d.line((x, 0, x, h), fill=(17, 24, 32), width=1)
        for y in range(0, h, 48):
            d.line((0, y, w, y), fill=(17, 24, 32), width=1)

        cx, cy = w // 2, h // 2 - 26
        d.rounded_rectangle((cx - 58, cy - 40, cx + 58, cy + 34), radius=12,
                            outline=(54, 72, 88), width=3)
        d.ellipse((cx - 20, cy - 20, cx + 20, cy + 20), outline=(54, 72, 88), width=3)
        d.ellipse((cx - 7, cy - 7, cx + 7, cy + 7), fill=(54, 72, 88))
        d.line((cx - 26, cy - 26, cx - 16, cy - 16), fill=(54, 72, 88), width=3)

        f1 = self.font(28, True)
        f2 = self.font(14)
        f3 = self.font(11)
        tw, _ = self._text_wh(d, title, f1)
        d.text(((w - tw) // 2, cy + 58), title, font=f1, fill=_WHITE)
        tw, _ = self._text_wh(d, detail, f2)
        d.text(((w - tw) // 2, cy + 100), detail, font=f2, fill=_MUTED)
        if hint:
            tw, _ = self._text_wh(d, hint, f3)
            d.text(((w - tw) // 2, h - 54), hint, font=f3, fill=(104, 122, 138))
        tw, _ = self._text_wh(d, "S04 · lamp panel", f3)
        d.text((w - tw - 16, 16), "S04 · lamp panel", font=f3, fill=(62, 78, 92))

        rgb = np.asarray(img)
        bgr = rgb[:, :, ::-1].copy()
        ok, buf = cv2.imencode(".jpg", bgr,
                               [int(cv2.IMWRITE_JPEG_QUALITY), self.jpeg_quality])
        return buf.tobytes() if ok else b""
