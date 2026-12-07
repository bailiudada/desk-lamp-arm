"""I4 语音接口的音频侧。

音频来源和识别服务是两件独立的事，所以这里只管「出 PCM」。
默认主用 PC 的 USB 麦克风，摄像头那路 PCMA 音轨作兜底（后门），
切换只改 settings.yaml 的 audio.primary，代码不动。
"""
from __future__ import annotations

import subprocess
from typing import Protocol


class AudioSource(Protocol):
    def open(self) -> None: ...
    def read(self, frames: int) -> bytes | None: ...
    def close(self) -> None: ...
    @property
    def sample_rate(self) -> int: ...


class UsbAudioSource:
    """PC 的 USB 麦克风，16kHz 单声道 s16le。

    需要 sounddevice（pip install sounddevice）。device=None 用系统默认输入。
    """

    def __init__(self, device: str | int | None = None, sample_rate: int = 16000,
                 block_ms: int = 30):
        self._device = device
        self._rate = sample_rate
        self._block = int(sample_rate * block_ms / 1000)
        self._stream = None
        self._buf: list[bytes] = []

    @property
    def sample_rate(self) -> int:
        return self._rate

    def open(self) -> None:
        import sounddevice as sd

        def _cb(indata, frames, time_info, status):  # noqa: ANN001
            self._buf.append(bytes(indata))

        self._stream = sd.RawInputStream(
            samplerate=self._rate, blocksize=self._block, device=self._device,
            channels=1, dtype="int16", callback=_cb)
        self._stream.start()

    def read(self, frames: int) -> bytes | None:
        if not self._buf:
            return None
        data = self._buf.pop(0)
        self._buf.clear()
        return data

    def close(self) -> None:
        if self._stream is not None:
            try:
                self._stream.stop()
                self._stream.close()
            finally:
                self._stream = None


class CameraAudioSource:
    """从摄像头 RTSP 里抽音轨（PCMA 8kHz）。

    不需要额外硬件，但采样率低、离人远，识别率要实测。
    用 ffmpeg 子进程转成 16k s16le 再从管道读，避免自己写解码。
    """

    def __init__(self, rtsp_url: str, out_rate: int = 16000, chunk_ms: int = 30):
        self.url = rtsp_url
        self._rate = out_rate
        self._chunk = int(out_rate * chunk_ms / 1000) * 2  # 16bit -> 2 字节
        self._proc: subprocess.Popen | None = None

    @property
    def sample_rate(self) -> int:
        return self._rate

    def open(self) -> None:
        cmd = [
            "ffmpeg", "-hide_banner", "-loglevel", "error",
            "-rtsp_transport", "tcp", "-i", self.url,
            "-vn", "-ac", "1", "-ar", str(self._rate),
            "-f", "s16le", "pipe:1",
        ]
        self._proc = subprocess.Popen(cmd, stdout=subprocess.PIPE)

    def read(self, frames: int) -> bytes | None:
        if self._proc is None or self._proc.stdout is None:
            return None
        data = self._proc.stdout.read(self._chunk)
        return data or None

    def close(self) -> None:
        if self._proc is not None:
            try:
                self._proc.terminate()
                self._proc.wait(timeout=2)
            except Exception:
                pass
            self._proc = None


def build_audio_source(cfg: dict, camera_url: str) -> AudioSource:
    """按配置造一个，失败自动回落。这就是留的那个后门。"""
    primary = cfg.get("primary", "usb")
    order = [primary, cfg.get("fallback", "camera")]
    for kind in order:
        try:
            if kind == "usb":
                src = UsbAudioSource(cfg.get("usb_device"),
                                     cfg.get("sample_rate", 16000),
                                     cfg.get("frame_ms", 30))
            elif kind == "camera":
                src = CameraAudioSource(camera_url, cfg.get("sample_rate", 16000),
                                        cfg.get("frame_ms", 30))
            else:
                continue
            src.open()
            return src
        except Exception:
            continue
    raise RuntimeError("USB 麦克风和摄像头音轨都打不开，语音功能不可用")
