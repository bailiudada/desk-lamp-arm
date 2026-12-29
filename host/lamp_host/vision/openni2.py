"""OpenNI2 薄封装（ctypes）—— 给老款 Orbbec Astra Pro 取深度。

为什么手写：Astra Pro 走的是 OpenNI 协议，不在 pyorbbecsdk v2 的支持列表里；
社区 Python 绑定（openni2 / primesense）没有 Python 3.14 的轮子。这里只包
「初始化 → 打开深度流 → 读帧 → 释放」，不追求 API 全覆盖。

::

    cam = OniCamera()          # 自动找 OpenNI2.dll
    cam.open()                 # 第一台设备 + 640x480@30 深度流
    depth_mm, intr = cam.read()
    cam.close()

DLL 查找顺序：构造参数 → 环境变量 ``OPENNI2_REDIST`` → 常见安装路径。
深度的前提是装了 Orbbec 的传感器驱动（否则设备管理器里 ``ORBBEC Depth Sensor``
是 Error，这里能初始化但会报 0 台深度设备）。

结构体/常量取自 OpenNI2 官方头文件（OniCTypes.h / OniCProperties.h / OniCEnums.h）。
"""
from __future__ import annotations

import ctypes as C
import math
import os
from pathlib import Path
from typing import Any

ONI_API_VERSION = 2002          # ONI_CREATE_API_VERSION(2, 2)
ONI_SENSOR_DEPTH = 3
ONI_PIXEL_FORMAT_DEPTH_1_MM = 100
ONI_PIXEL_FORMAT_DEPTH_100_UM = 101
PROP_HORIZONTAL_FOV = 1
PROP_VERTICAL_FOV = 2
PROP_VIDEO_MODE = 3
PROP_MIRRORING = 7

_CANDIDATES = (
    r"C:\Program Files\Orbbec\OpenNI2\Redist\OpenNI2.dll",
    r"C:\Program Files\OpenNI2\Redist\OpenNI2.dll",
    r"C:\Program Files (x86)\OpenNI2\Redist\OpenNI2.dll",
    r"C:\OpenNI2\Redist\OpenNI2.dll",
)


class _Version(C.Structure):
    _fields_ = [("major", C.c_int), ("minor", C.c_int),
                ("maintenance", C.c_int), ("build", C.c_int)]


class _VideoMode(C.Structure):
    _fields_ = [("pixelFormat", C.c_int), ("resolutionX", C.c_int),
                ("resolutionY", C.c_int), ("fps", C.c_int)]


class _SensorInfo(C.Structure):
    _fields_ = [("sensorType", C.c_int), ("numSupportedVideoModes", C.c_int),
                ("pSupportedVideoModes", C.POINTER(_VideoMode))]


class _DeviceInfo(C.Structure):
    _fields_ = [("uri", C.c_char * 256), ("vendor", C.c_char * 256),
                ("name", C.c_char * 256), ("serialNumber", C.c_char * 256),
                ("usbVendorId", C.c_ushort), ("usbProductId", C.c_ushort)]


class _Frame(C.Structure):
    _fields_ = [("dataSize", C.c_int), ("data", C.c_void_p),
                ("sensorType", C.c_int), ("timestamp", C.c_uint64),
                ("frameIndex", C.c_int), ("width", C.c_int),
                ("height", C.c_int), ("videoMode", _VideoMode),
                ("croppingEnabled", C.c_int), ("cropOriginX", C.c_int),
                ("cropOriginY", C.c_int), ("stride", C.c_int)]


def find_dll(dll_dir: str | Path | None = None) -> str | None:
    """返回 OpenNI2.dll 的完整路径；找不到返回 None。"""
    def _probe(p: Path) -> str | None:
        for cand in (p, p / "OpenNI2.dll", p / "Redist" / "OpenNI2.dll"):
            if cand.is_file() and cand.name.lower() == "openni2.dll":
                return str(cand)
        return None

    if dll_dir:
        hit = _probe(Path(dll_dir))
        if hit:
            return hit
    env = os.environ.get("OPENNI2_REDIST")
    if env:
        hit = _probe(Path(env))
        if hit:
            return hit
    for cand in _CANDIDATES:
        if Path(cand).is_file():
            return cand
    return None


class OniCamera:
    """OpenNI2 深度相机：``open() / read() / close()``。"""

    def __init__(self, dll_dir: str | None = None, uri: str | None = None,
                 width: int = 640, height: int = 480, fps: int = 30):
        self.dll_dir = dll_dir
        self.want = (width, height, fps)
        self.want_uri = uri
        self._lib: Any = None
        self._dev = C.c_void_p()
        self._stream = C.c_void_p()
        self._opened = False
        self.depth_mirrored = False
        self.device_name = ""
        self.uri = ""
        self.mode: tuple[int, int, int, int] | None = None

    # ---------------- 生命周期 ----------------
    def open(self) -> None:
        dll = find_dll(self.dll_dir)
        if not dll:
            raise RuntimeError(
                "找不到 OpenNI2.dll。先装 Orbbec OpenNI SDK（Windows x64）"
                "（含传感器驱动），或把 vision.depth.openni2_dir 指向 "
                "…\\OpenNI2\\Redist，或设置环境变量 OPENNI2_REDIST。")
        self._lib = C.CDLL(dll)
        self._bind()
        st = self._lib.oniInitialize(ONI_API_VERSION)
        if st != 0:
            raise RuntimeError(f"oniInitialize 失败 status={st}：{self._err()}")
        infos = self._list_devices()
        if not infos:
            raise RuntimeError("OpenNI2 初始化成功，但枚举到 0 台设备："
                               "先确认 Orbbec 驱动装好、设备管理器无感叹号。")
        info = self._pick(infos)
        st = self._lib.oniDeviceOpen(info.uri, C.byref(self._dev))
        if st != 0:
            raise RuntimeError(f"oniDeviceOpen 失败：{self._err()}")
        sensor = self._lib.oniDeviceGetSensorInfo(self._dev, ONI_SENSOR_DEPTH)
        if not sensor:
            raise RuntimeError("设备没有深度传感器：多数是驱动没装上（只有 UVC 彩色）")
        st = self._lib.oniDeviceCreateStream(self._dev, ONI_SENSOR_DEPTH,
                                             C.byref(self._stream))
        if st != 0:
            raise RuntimeError(f"创建深度流失败：{self._err()}")
        # 不显式 oniStreamSetProperty(VIDEO_MODE)：Astra Pro（orbbec.dll 2.3.0.86）
        # 上显式设模式后帧时间戳正常但深度数据全 0（NiViewer/官方 sample 都不设，
        # 用默认模式 640x480@30 1mm，实测有数据）。这里只查询默认模式用于显示。
        mode = _VideoMode()
        size = C.c_int(C.sizeof(_VideoMode))
        st = self._lib.oniStreamGetProperty(self._stream, PROP_VIDEO_MODE,
                                            C.byref(mode), C.byref(size))
        if st != 0:
            mode = self._choose_mode(sensor.contents)
        st = self._lib.oniStreamStart(self._stream)
        if st != 0:
            raise RuntimeError(f"启动深度流失败：{self._err()}")
        mirror = C.c_int()
        size = C.c_int(C.sizeof(mirror))
        result = self._lib.oniStreamGetProperty(
            self._stream, PROP_MIRRORING, C.byref(mirror), C.byref(size),
        )
        self.depth_mirrored = result == 0 and bool(mirror.value)
        self.mode = (mode.resolutionX, mode.resolutionY, mode.fps,
                     mode.pixelFormat)
        self.device_name = info.name.decode("utf-8", "replace").strip("\x00")
        self.uri = info.uri.decode("utf-8", "replace").strip("\x00")
        self._opened = True

    def close(self) -> None:
        if self._lib is None:
            return
        try:
            if self._stream:
                self._lib.oniStreamStop(self._stream)
                self._lib.oniStreamDestroy(self._stream)
            if self._dev:
                self._lib.oniDeviceClose(self._dev)
        finally:
            try:
                self._lib.oniShutdown()
            except Exception:
                pass
            self._lib = None
            self._opened = False

    def __enter__(self):
        self.open()
        return self

    def __exit__(self, *exc):
        self.close()

    # ---------------- 读帧 ----------------
    def read(self):
        """阻塞读一帧：返回 (uint16 深度图 mm, Intrinsics)。"""
        if not self._opened:
            raise RuntimeError("相机还没 open()")
        frame = C.POINTER(_Frame)()
        st = self._lib.oniStreamReadFrame(self._stream, C.byref(frame))
        if st != 0:
            raise RuntimeError(f"读深度帧失败：{self._err()}")
        try:
            f = frame.contents
            import numpy as np
            buf = C.string_at(f.data, f.dataSize)
            px = np.frombuffer(buf, dtype=np.uint16)
            stride_px = f.stride // 2 if f.stride else f.width
            px = px.reshape(f.height, stride_px)[:, :f.width]
            # UVC 彩色图按原图方向输出，先消除驱动的深度镜像再按内参反投影。
            if self.depth_mirrored:
                px = px[:, ::-1]
            px = px.copy()
            if f.videoMode.pixelFormat == ONI_PIXEL_FORMAT_DEPTH_100_UM:
                px = (px // 10).astype(np.uint16)      # 0.1mm → 1mm
            return px, self._intrinsics(f.width, f.height)
        finally:
            self._lib.oniFrameRelease(frame)

    # ---------------- 内部 ----------------
    def _bind(self) -> None:
        lib = self._lib
        lib.oniInitialize.argtypes = [C.c_int]
        lib.oniInitialize.restype = C.c_int
        lib.oniShutdown.argtypes = []
        lib.oniShutdown.restype = None
        lib.oniGetVersion.argtypes = []
        lib.oniGetVersion.restype = _Version
        lib.oniGetDeviceList.argtypes = [C.POINTER(C.POINTER(_DeviceInfo)),
                                         C.POINTER(C.c_int)]
        lib.oniGetDeviceList.restype = C.c_int
        lib.oniDeviceOpen.argtypes = [C.c_char_p, C.POINTER(C.c_void_p)]
        lib.oniDeviceOpen.restype = C.c_int
        lib.oniDeviceClose.argtypes = [C.c_void_p]
        lib.oniDeviceClose.restype = C.c_int
        lib.oniDeviceGetSensorInfo.argtypes = [C.c_void_p, C.c_int]
        lib.oniDeviceGetSensorInfo.restype = C.POINTER(_SensorInfo)
        lib.oniDeviceCreateStream.argtypes = [C.c_void_p, C.c_int,
                                              C.POINTER(C.c_void_p)]
        lib.oniDeviceCreateStream.restype = C.c_int
        # 老版 OpenNI2 没有 oniStreamSetVideoMode，视频模式走 setProperty(VIDEO_MODE)
        lib.oniStreamSetProperty.argtypes = [C.c_void_p, C.c_int, C.c_void_p,
                                             C.c_int]
        lib.oniStreamSetProperty.restype = C.c_int
        lib.oniStreamStart.argtypes = [C.c_void_p]
        lib.oniStreamStart.restype = C.c_int
        lib.oniStreamStop.argtypes = [C.c_void_p]
        lib.oniStreamStop.restype = None
        lib.oniStreamDestroy.argtypes = [C.c_void_p]
        lib.oniStreamDestroy.restype = None
        lib.oniStreamReadFrame.argtypes = [C.c_void_p,
                                           C.POINTER(C.POINTER(_Frame))]
        lib.oniStreamReadFrame.restype = C.c_int
        lib.oniFrameRelease.argtypes = [C.POINTER(_Frame)]
        lib.oniFrameRelease.restype = None
        lib.oniStreamGetProperty.argtypes = [C.c_void_p, C.c_int, C.c_void_p,
                                             C.POINTER(C.c_int)]
        lib.oniStreamGetProperty.restype = C.c_int
        lib.oniGetExtendedError.argtypes = []
        lib.oniGetExtendedError.restype = C.c_char_p

    def _err(self) -> str:
        try:
            msg = self._lib.oniGetExtendedError()
            return msg.decode("utf-8", "replace") if msg else ""
        except Exception:
            return ""

    def _list_devices(self) -> list:
        arr = C.POINTER(_DeviceInfo)()
        n = C.c_int(0)
        st = self._lib.oniGetDeviceList(C.byref(arr), C.byref(n))
        if st != 0:
            raise RuntimeError(f"oniGetDeviceList 失败：{self._err()}")
        return [arr[i] for i in range(n.value)]

    def _pick(self, infos: list):
        if self.want_uri:
            for info in infos:
                if info.uri.decode("utf-8", "replace").strip("\x00") == self.want_uri:
                    return info
        return infos[0]

    def _choose_mode(self, sensor: _SensorInfo) -> _VideoMode:
        """优先 640x480@30 的 1mm 深度；找不到退化到第一档。"""
        n = sensor.numSupportedVideoModes
        modes = [sensor.pSupportedVideoModes[i] for i in range(n)]
        w, h, fps = self.want
        for want_pf in (ONI_PIXEL_FORMAT_DEPTH_1_MM,
                        ONI_PIXEL_FORMAT_DEPTH_100_UM):
            for m in modes:
                if (m.resolutionX == w and m.resolutionY == h
                        and m.pixelFormat == want_pf):
                    return m
        for m in modes:
            if m.pixelFormat in (ONI_PIXEL_FORMAT_DEPTH_1_MM,
                                 ONI_PIXEL_FORMAT_DEPTH_100_UM):
                return m
        raise RuntimeError("设备没有可用的深度视频模式（驱动/固件异常）")

    def _intrinsics(self, width: int, height: int):
        from .depth import Intrinsics
        hfov, vfov = C.c_float(-1.0), C.c_float(-1.0)
        size = C.c_int(4)
        ok = (self._lib.oniStreamGetProperty(self._stream, PROP_HORIZONTAL_FOV,
                                             C.byref(hfov), C.byref(size)) == 0)
        if not ok or hfov.value <= 0:
            raise RuntimeError("读不到深度流水平视场角，无法算内参")
        fx = width / (2.0 * math.tan(hfov.value / 2.0))
        fy = fx
        ok = (self._lib.oniStreamGetProperty(self._stream, PROP_VERTICAL_FOV,
                                             C.byref(vfov), C.byref(size)) == 0)
        if ok and vfov.value > 0:
            fy = height / (2.0 * math.tan(vfov.value / 2.0))
        return Intrinsics(fx=fx, fy=fy, cx=width / 2.0, cy=height / 2.0,
                          width=width, height=height)

    def version(self) -> str:
        v = self._lib.oniGetVersion()
        return f"{v.major}.{v.minor}.{v.maintenance}.{v.build}"


__all__ = ["OniCamera", "find_dll", "ONI_SENSOR_DEPTH"]
