"""S02 深度几何：深度图 → 桌面系坐标（按 docs/坐标系规范.md §4 / §5 / §6）。

约定
----
* 深度单位 mm，0 = 无效；彩色与深度必须已对齐（D2C）。
* 桌面系 D：原点 = 底座轴线与桌面交点，x 向前 / y 向左 / z 向上，单位 cm。
* 相机 → 桌面用**固定 4×4 外参 T**（相机 mm → 桌面 cm）；相机一挪就重标。
  四点单应已废弃（规范 §3.3），本模块不再提供，也不要再接回 ``process()``。
* 检测坐标：x/y 取框内有效点云的中位数，z 取点云 **90 分位**（物体上表面）；
  有效点 < ``min_points`` 时坐标必须为 null，``reason="sparse"``。
* 只依赖 numpy；相机 SDK 只在 ``DepthSource`` 里惰性 import，
  没装 SDK / 没插相机时导入本模块不受影响。
"""
from __future__ import annotations

import math

import json
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import numpy as np


@dataclass
class Intrinsics:
    """深度图内参（与彩色对齐后的那份）。"""

    fx: float
    fy: float
    cx: float
    cy: float
    width: int = 0
    height: int = 0

    def to_dict(self) -> dict:
        return {"fx": round(self.fx, 2), "fy": round(self.fy, 2),
                "cx": round(self.cx, 2), "cy": round(self.cy, 2),
                "width": self.width, "height": self.height}


@dataclass
class DepthFrame:
    """一帧对齐后的深度图（uint16 毫米，0 = 无效）。"""

    depth_mm: Any
    intr: Intrinsics
    ts: float = 0.0


# ---------------------------------------------------------------- 取样

def _clip_box(box, w: int, h: int, inset: float = 0.15) -> tuple[int, int, int, int]:
    """框向内收一点再取样：边缘常混进背景，直接取到框边会让中位数偏大。"""
    x1, y1, x2, y2 = (float(v) for v in box)
    dx, dy = (x2 - x1) * inset, (y2 - y1) * inset
    x1, x2 = x1 + dx, x2 - dx
    y1, y2 = y1 + dy, y2 - dy
    x1, y1 = max(0, int(round(x1))), max(0, int(round(y1)))
    x2, y2 = min(w, int(round(x2))), min(h, int(round(y2)))
    return x1, y1, max(x1 + 1, x2), max(y1 + 1, y2)


def sample_depth(depth_mm, box, *, max_mm: float = 8000.0,
                 step: int = 2) -> tuple[float | None, int]:
    """框内有效深度像素的 (中位数 mm, 有效点数)。

    返回点数是为了让调用方按规范判 ``sparse``（<30 点不当作有效测量）——
    只返回中位数会把「金属/玻璃上一个噪点」当成物体。
    """
    if depth_mm is None or box is None:
        return None, 0
    h, w = depth_mm.shape[:2]
    x1, y1, x2, y2 = _clip_box(box, w, h)
    region = depth_mm[y1:y2:step, x1:x2:step]
    valid = (region > 0) & (region < max_mm)
    n = int(valid.sum())
    if n == 0:
        return None, 0
    return float(np.median(region[valid])), n


def camera_point(u: float, v: float, z_mm: float,
                 intr: Intrinsics) -> tuple[float, float, float]:
    """像素 + 深度 → 相机系点（mm）。x 右、y 下、z 向前。"""
    x = (u - intr.cx) * z_mm / intr.fx
    y = (v - intr.cy) * z_mm / intr.fy
    return x, y, z_mm


# ASTRA PRO 彩色规格表视场角（H 80.9° / V 51.7°）。没做 D2C 时用它把彩色像素
# 近似换算到深度像素；差距见图：彩色更广，同一个物体在彩色里比在深度里"小"。
COLOR_HFOV_DEG = 80.9
COLOR_VFOV_DEG = 51.7


def _color_ray(u: float, v: float, color_w: int, color_h: int,
               hfov_deg: float, vfov_deg: float,
               color_intrinsics: dict | None):
    """彩色像素 → 深度相机的归一化视线 (xn, yn)。

    有 ``color_intrinsics``（A4 自标定产物：fx/fy/cx/cy，像素）时直接按针孔模型
    反投影；否则退回规格 FOV + 画面中心近似。
    """
    if color_intrinsics:
        fx_c = float(color_intrinsics["fx"])
        fy_c = float(color_intrinsics["fy"])
        cx_c = float(color_intrinsics["cx"])
        cy_c = float(color_intrinsics["cy"])
        if fx_c > 0 and fy_c > 0:
            return (u - cx_c) / fx_c, (v - cy_c) / fy_c
    fx_c = color_w / (2.0 * np.tan(np.radians(hfov_deg) / 2.0))
    fy_c = color_h / (2.0 * np.tan(np.radians(vfov_deg) / 2.0))
    return (u - color_w / 2.0) / fx_c, (v - color_h / 2.0) / fy_c


def color_to_depth_point(u: float, v: float, color_w: int, color_h: int,
                         intr: Intrinsics, *,
                         hfov_deg: float = COLOR_HFOV_DEG,
                         vfov_deg: float = COLOR_VFOV_DEG,
                         color_intrinsics: dict | None = None) -> tuple[float, float]:
    """彩色像素 → 深度像素（针孔近似：光轴平行、无畸变）。

    ``color_intrinsics`` 为 A4 自标定的彩色内参（fx/fy/cx/cy）；没有则按规格 FOV
    与画面中心近似。
    """
    xn, yn = _color_ray(u, v, color_w, color_h, hfov_deg, vfov_deg,
                        color_intrinsics)
    return intr.cx + xn * intr.fx, intr.cy + yn * intr.fy


def color_box_to_depth_box(box, color_w: int, color_h: int, intr: Intrinsics, *,
                           hfov_deg: float = COLOR_HFOV_DEG,
                           vfov_deg: float = COLOR_VFOV_DEG,
                           color_intrinsics: dict | None = None) -> tuple[int, int, int, int]:
    """彩色检测框 → 深度图上的框（供 sample_depth / measure_box 使用）。"""
    x1, y1, x2, y2 = (float(v) for v in box)
    u1, v1 = color_to_depth_point(x1, y1, color_w, color_h, intr,
                                  hfov_deg=hfov_deg, vfov_deg=vfov_deg,
                                  color_intrinsics=color_intrinsics)
    u2, v2 = color_to_depth_point(x2, y2, color_w, color_h, intr,
                                  hfov_deg=hfov_deg, vfov_deg=vfov_deg,
                                  color_intrinsics=color_intrinsics)
    u1, u2 = sorted((u1, u2))
    v1, v2 = sorted((v1, v2))
    return (max(0, int(round(u1))), max(0, int(round(v1))),
            min(intr.width or color_w, int(round(u2))),
            min(intr.height or color_h, int(round(v2))))


# ---------------------------------------------------------------- 外参标定

class Calib:
    """相机 → 桌面的固定 4×4 外参（规范 §5）。

    ``T`` 把相机系点 ``[Xmm, Ymm, Zmm, 1]`` 变成桌面系 ``[x, y, z_world, 1]``（cm），
    ``z_world`` 以标定原点为 0；对外报的 z 还要减 ``desk_height_cm``（h=12.0±0.5）。
    """

    def __init__(self, matrix, desk_height_cm: float = 12.0):
        m = np.asarray(matrix, dtype=np.float64)
        if m.shape != (4, 4):
            raise ValueError(f"外参 T 必须是 4x4，收到 {m.shape}")
        self.matrix = m
        self.desk_height_cm = float(desk_height_cm)
        self.residual_mm: dict | None = None

    # ---------- 坐标换算 ----------
    def transform(self, pts_mm) -> np.ndarray:
        """(N,3) 相机系 mm → (N,3) 桌面系 cm（z 已减 h）。"""
        pts = np.asarray(pts_mm, dtype=np.float64).reshape(-1, 3)
        homo = np.hstack([pts, np.ones((len(pts), 1))])
        out = (homo @ self.matrix.T)[:, :3]
        out[:, 2] -= self.desk_height_cm
        return out

    def to_desk(self, u: float, v: float, z_mm: float,
                intr: Intrinsics) -> tuple[float, float, float] | None:
        """单像素 → (x, y, z) cm；z_mm 无效时返回 None。"""
        if z_mm is None or z_mm <= 0:
            return None
        x, y, z = camera_point(u, v, z_mm, intr)
        out = self.transform([(x, y, z)])[0]
        return (round(float(out[0]), 1), round(float(out[1]), 1),
                round(float(out[2]), 1))

    def measure_box(self, depth_mm, box, *, intr: Intrinsics,
                    min_points: int = 30, max_mm: float = 8000.0,
                    step: int = 2, aim_top: bool = False) -> dict:
        """框内点云转桌面坐标，可从顶部的一片点云取同一个照射目标。"""
        if depth_mm is None or box is None:
            return {"x": None, "y": None, "z": None,
                    "n_points": 0, "valid": False, "reason": "no_depth"}
        h, w = depth_mm.shape[:2]
        x1, y1, x2, y2 = _clip_box(box, w, h, inset=0.06 if aim_top else 0.15)
        region = depth_mm[y1:y2:step, x1:x2:step]
        measured = region > 0
        valid = measured & (region < max_mm)
        n = int(valid.sum())
        if n == 0:
            return {"x": None, "y": None, "z": None, "n_points": 0, "valid": False,
                    "reason": "out_of_range" if measured.any() else "no_depth"}
        if n < int(min_points):
            return {"x": None, "y": None, "z": None,
                    "n_points": n, "valid": False, "reason": "sparse"}

        us = np.arange(x1, x2, step, dtype=np.float64)
        vs = np.arange(y1, y2, step, dtype=np.float64)
        uu, vv = np.meshgrid(us, vs)
        zc = region[valid].astype(np.float64)
        u = uu[valid]
        v = vv[valid]
        xc = (u - intr.cx) * zc / intr.fx
        yc = (v - intr.cy) * zc / intr.fy
        desk = self.transform(np.stack([xc, yc, zc], axis=1))
        if aim_top:
            # 去掉比框内近侧物体远很多的点，避免高处背景盖过真实顶面。
            near_depth = float(np.percentile(zc, 25))
            foreground_mask = zc <= near_depth + max(80.0, 0.08 * near_depth)
            if y2 - y1 > 1.25 * (x2 - x1):
                # 细长物品的瓶盖或顶部失去深度时，不把下段当顶部。
                foreground_mask &= v <= y1 + 0.30 * (y2 - y1)
            foreground = desk[foreground_mask]
            required = max(5, math.ceil(min_points * 0.15))
            if len(foreground) >= required:
                top_z = float(np.percentile(foreground[:, 2], 95))
                top = foreground[np.abs(foreground[:, 2] - top_z) <= 2.0]
            else:
                top = foreground
            if len(top) < required:
                return {"x": None, "y": None, "z": None, "n_points": n,
                        "valid": False, "reason": "top_sparse"}
            x, y, z = np.median(top, axis=0)
        else:
            x, y = np.median(desk[:, :2], axis=0)
            z = np.percentile(desk[:, 2], 90)
        return {
            "x": round(float(x), 1),
            "y": round(float(y), 1),
            "z": round(float(z), 1),
            "n_points": n,
            "valid": True,
            "reason": None,
        }

    # ---------- 标定 ----------
    @classmethod
    def from_points(cls, pts_cam_mm, pts_desk_cm,
                    desk_height_cm: float = 12.0) -> "Calib":
        """≥4 对三维同名点 → Umeyama（带尺度）求 T；残差超标直接报错（规范 §5）。

        相机 mm → 桌面 cm 本身带 10× 尺度差，所以必须估尺度，不能只用刚体 Kabsch。
        """
        pc = np.asarray(pts_cam_mm, dtype=np.float64).reshape(-1, 3)
        pd = np.asarray(pts_desk_cm, dtype=np.float64).reshape(-1, 3)
        if len(pc) < 4 or pc.shape != pd.shape:
            raise ValueError("标定至少需要 4 对三维同名点（相机 mm / 桌面 cm）")
        cc, cd = pc.mean(axis=0), pd.mean(axis=0)
        p0, d0 = pc - cc, pd - cd
        cov = p0.T @ d0 / len(pc)
        u, s, vt = np.linalg.svd(cov)
        d = 1.0 if np.linalg.det(vt.T @ u.T) > 0 else -1.0
        rot = vt.T @ np.diag([1.0, 1.0, d]) @ u.T
        var_p = (p0 ** 2).sum() / len(pc)
        scale = float(np.trace(np.diag(s)) / var_p) if var_p > 0 else 1.0
        t = cd - scale * (rot @ cc)
        calib = cls(np.vstack([np.hstack([scale * rot, t[:, None]]),
                               [0, 0, 0, 1]]), desk_height_cm)
        # pd/输出是 cm，规范里的残差门限是 mm，这里必须换算（否则 4cm 也能过 10mm 门限）
        err_mm = np.linalg.norm(scale * (rot @ pc.T).T + t - pd, axis=1) * 10.0
        calib.residual_mm = {"mean": round(float(err_mm.mean()), 2),
                             "max": round(float(err_mm.max()), 2), "n": len(pc)}
        if calib.residual_mm["mean"] > 10 or calib.residual_mm["max"] > 15:
            raise ValueError(
                f"标定残差超标：平均 {calib.residual_mm['mean']}mm、"
                f"最大 {calib.residual_mm['max']}mm（规范要求 ≤10 / ≤15）")
        return calib

    def save(self, path) -> Path:
        p = Path(path)
        p.parent.mkdir(parents=True, exist_ok=True)
        p.write_text(json.dumps({
            "T": self.matrix.tolist(),
            "desk_height_cm": self.desk_height_cm,
            "residual_mm": self.residual_mm,
        }, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
        return p

    @classmethod
    def load(cls, path) -> "Calib":
        data = json.loads(Path(path).read_text(encoding="utf-8"))
        calib = cls(data["T"], data.get("desk_height_cm", 12.0))
        calib.residual_mm = data.get("residual_mm")
        return calib


# ---------------------------------------------------------------- 深度源

def _import_sdk():
    """Orbbec SDK v2（pyorbbecsdk2）：只支持 Gemini/Femto/Astra 2 等新设备。"""
    import importlib
    for name in ("pyorbbecsdk2", "pyorbbecsdk"):
        try:
            return importlib.import_module(name)
        except ImportError:
            continue
    raise RuntimeError(
        "未安装 Orbbec SDK。Python 3.14 / Windows 先试：\n"
        "  python -m pip install pyorbbecsdk2\n"
        "装完跑 python tools/orbbec_probe.py 确认能看到相机。")


class OpenNIDepthSource:
    """OpenNI2 后端：老款 Astra Pro 这类 OpenNI 协议设备（规范 §6）。

    彩色仍走 UVC（``camera.uvc_*``），这里只取深度；``read()`` 返回
    ``(None, DepthFrame)``，因为 OpenNI2 这路没有对齐好的彩色帧。
    需要 Orbbec 传感器驱动 + OpenNI2.dll（见 ``vision.depth.openni2_dir``）。
    """

    def __init__(self, *, dll_dir: str | None = None, uri: str | None = None):
        self.dll_dir = dll_dir
        self.uri = uri
        self._cam = None

    def open(self) -> None:
        from .openni2 import OniCamera
        self._cam = OniCamera(dll_dir=self.dll_dir, uri=self.uri)
        self._cam.open()

    def read(self) -> tuple[Any, DepthFrame | None]:
        if self._cam is None:
            raise RuntimeError("OpenNIDepthSource 还没 open()")
        depth, intr = self._cam.read()
        return None, DepthFrame(depth, intr, ts=time.time())

    def close(self) -> None:
        if self._cam is not None:
            self._cam.close()
            self._cam = None



class DepthSource:
    """Astra Pro 深度流薄封装：``open() / read() / close()``（规范 §6）。

    只做「拿一帧对齐好的彩色 + 深度」，不掺业务逻辑；SDK 缺失/设备没插时
    ``open()`` 抛 ``RuntimeError``，其余模块照常导入。

    SDK 调用序列按 pyorbbecsdk2 文档写；v1 兼容层字段名不同，真机跑通后
    按探针输出再收紧（见 tools/orbbec_probe.py）。
    """

    def __init__(self, *, serial: str = "", width: int = 640, height: int = 480,
                 fps: int = 30):
        self.serial = serial
        self.width, self.height, self.fps = width, height, fps
        self._sdk = None
        self._pipeline = None

    def open(self) -> None:
        sdk = _import_sdk()
        self._sdk = sdk
        self._pipeline = sdk.Pipeline()
        cfg = sdk.Config()
        color = self._profile(sdk, sdk.OBStreamType.COLOR, cfg)
        depth = self._profile(sdk, sdk.OBStreamType.DEPTH, cfg)
        if color is None or depth is None:
            raise RuntimeError("相机没有同时提供彩色与深度流，检查设备是否被其他程序占用")
        self._pipeline.enable_stream(color)
        self._pipeline.enable_stream(depth)
        self._pipeline.start(cfg)

    def _profile(self, sdk, stream_type, cfg):
        """挑第一个支持的分辨率；没有 640x480 就退到第一档。"""
        try:
            profiles = self._pipeline.get_stream_profile_list(stream_type)
        except Exception:                       # v1/v2 方法名差异
            return None
        try:
            return profiles.get_video_stream_profile(self.width, self.height,
                                                     sdk.OBFormat.RGB, self.fps)
        except Exception:
            try:
                return profiles.get_default_video_stream_profile()
            except Exception:
                return None

    def read(self) -> tuple[Any, DepthFrame | None]:
        """返回 (彩色 BGR 或 None, DepthFrame)。深度未对齐时宁可不给。"""
        if self._pipeline is None:
            raise RuntimeError("DepthSource 还没 open()")
        frames = self._pipeline.wait_for_frames(1000)
        if frames is None:
            return None, None
        df = frames.get_depth_frame()
        if df is None:
            return None, None
        h, w = df.get_height(), df.get_width()
        depth_mm = np.frombuffer(df.get_data(), dtype=np.uint16).reshape(h, w)
        intr = self._intrinsics(df)
        color = None
        try:
            cf = frames.get_color_frame()
            if cf is not None:
                color = np.frombuffer(cf.get_data(), dtype=np.uint8).reshape(
                    cf.get_height(), cf.get_width(), 3)
        except Exception:
            color = None
        try:
            ts = df.get_timestamp_us() / 1e6
        except Exception:
            ts = 0.0
        return color, DepthFrame(depth_mm, intr, ts=ts)

    @staticmethod
    def _intrinsics(df) -> Intrinsics:
        try:
            p = df.get_stream_profile()
            i = p.get_intrinsic()
            return Intrinsics(float(i.fx), float(i.fy), float(i.cx), float(i.cy),
                              int(df.get_width()), int(df.get_height()))
        except Exception as e:                   # 拿不到内参就没法反投影
            raise RuntimeError(f"深度流没有内参，无法反投影：{e}") from e

    def close(self) -> None:
        if self._pipeline is not None:
            try:
                self._pipeline.stop()
            except Exception:
                pass
            self._pipeline = None


__all__ = ["Intrinsics", "DepthFrame", "sample_depth", "camera_point",
           "COLOR_HFOV_DEG", "COLOR_VFOV_DEG",
           "color_to_depth_point", "color_box_to_depth_box",
           "Calib", "DepthSource", "OpenNIDepthSource"]
