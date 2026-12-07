"""I4 的闭环：麦克风 → 断句 → 识别 → 决策 → 合成 → 播出来。

为什么单独一个 pipeline，而不是塞进 runtime 主循环
--------------------------------------------------
主循环的节奏是「视觉 25fps + 设备轮询」，语音是「等一句话、处理 1.5 秒」，
两者时间尺度差两个数量级。混在一起会让视觉掉帧，或者让语音被视觉的 sleep 切碎。
所以语音自己开一条线程，只通过 ``on_utterance(text)`` 这一个回调跟主循环交界。

断句（VAD）为什么不用模型
------------------------
现场就一个人对着台灯说话，环境是安静的桌面。能量门限 + 静音计时足够，
而且零依赖、零延迟、断网可用。真要做唤醒词再上 KWS，那是另一个量级的事。
"""
from __future__ import annotations

import io
import math
import struct
import tempfile
import threading
import wave
from typing import Callable, Protocol


class AudioSource(Protocol):
    sample_rate: int
    def open(self) -> None: ...
    def read(self, frames: int) -> bytes | None: ...
    def close(self) -> None: ...


class AsrProtocol(Protocol):
    def asr(self, pcm: bytes, fmt: str = "pcm") -> str: ...


class TtsProtocol(Protocol):
    def tts(self, text: str, fmt: str = "wav") -> bytes: ...


def rms_of(pcm: bytes) -> float:
    """16bit 小端单声道的归一化 RMS（0~1）。空数据返回 0。"""
    n = len(pcm) // 2
    if n <= 0:
        return 0.0
    samples = struct.unpack("<%dh" % n, pcm[: n * 2])
    total = sum(s * s for s in samples)
    return math.sqrt(total / n) / 32768.0


def play_wav(data: bytes, sample_rate: int = 16000) -> None:
    """播一段 wav。优先 sounddevice，没有就退到系统播放器。

    失败不抛异常——播不出来最多是没听见回复，不该让语音线程死掉。
    """
    if not data:
        return
    try:
        import numpy as np
        import sounddevice as sd

        with wave.open(io.BytesIO(data), "rb") as wf:
            rate = wf.getframerate()
            frames = wf.readframes(wf.getnframes())
        audio = np.frombuffer(frames, dtype=np.int16)
        sd.play(audio, rate)
        sd.wait()
        return
    except Exception:
        pass

    try:                                   # Windows 兜底：winsound 只能播文件
        import winsound

        with tempfile.NamedTemporaryFile(suffix=".wav", delete=False) as fp:
            fp.write(data)
            path = fp.name
        winsound.PlaySound(path, winsound.SND_FILENAME)
    except Exception as exc:
        print(f"[voice] 播放失败（不影响对话）: {exc}")


class VoicePipeline:
    """一条语音线程。start() 之后靠 stop_event 退出，不要 join 太久。"""

    def __init__(self, audio: AudioSource, asr: AsrProtocol, tts: TtsProtocol,
                 on_utterance: Callable[[str], object],
                 vad_threshold: float = 0.02, silence_ms: int = 700,
                 min_ms: int = 300, max_ms: int = 12000,
                 speak_reply: bool = True):
        self.audio = audio
        self.asr = asr
        self.tts = tts
        self.on_utterance = on_utterance
        self.vad = max(0.001, float(vad_threshold))
        self.silence_ms = int(silence_ms)
        self.min_ms = int(min_ms)
        self.max_ms = int(max_ms)
        self.speak_reply = speak_reply
        self._thread: threading.Thread | None = None
        self._stop = threading.Event()
        self.last_text = ""
        self.last_error = ""

    # ---------------- 生命周期 ----------------
    def start(self) -> None:
        if self._thread and self._thread.is_alive():
            return
        self._stop.clear()
        self._thread = threading.Thread(target=self._run, name="voice", daemon=True)
        self._thread.start()

    def stop(self, timeout: float = 2.0) -> None:
        self._stop.set()
        if self._thread:
            self._thread.join(timeout=timeout)

    # ---------------- 内部 ----------------
    def _collect_utterance(self, block_ms: int) -> bytes | None:
        """读到一个完整句子就返回 PCM，否则 None。"""
        chunks: list[bytes] = []
        voiced = 0
        silence = 0
        started = False

        while not self._stop.is_set():
            block = self.audio.read(0)
            if not block:
                return None
            loud = rms_of(block) >= self.vad
            if loud:
                started = True
                silence = 0
                voiced += block_ms
                chunks.append(block)
            elif started:
                silence += block_ms
                chunks.append(block)          # 尾巴也留着，别把最后一个字切掉
                if silence >= self.silence_ms:
                    break
            if voiced >= self.max_ms:
                break
        if not started or voiced < self.min_ms:
            return None
        return b"".join(chunks)

    def _run(self) -> None:
        cfg_block_ms = 30
        self.audio.open()
        print("[voice] 已启动，等一句话…")
        try:
            while not self._stop.is_set():
                pcm = self._collect_utterance(cfg_block_ms)
                if not pcm:
                    continue
                try:
                    text = self.asr.asr(pcm)
                except Exception as exc:
                    self.last_error = str(exc)
                    print(f"[voice] 识别失败: {exc}")
                    continue
                text = (text or "").strip()
                if not text:
                    continue
                self.last_text = text
                print(f"[voice] 听到：{text}")

                try:
                    plan = self.on_utterance(text)
                except Exception as exc:       # 决策层挂了也不能让麦克风停
                    self.last_error = str(exc)
                    print(f"[voice] 处理失败: {exc}")
                    continue

                reply = getattr(plan, "reply", "") or ""
                if reply and self.speak_reply:
                    try:
                        play_wav(self.tts.tts(reply), self.audio.sample_rate)
                    except Exception as exc:
                        self.last_error = str(exc)
                        print(f"[voice] 合成/播放失败: {exc}")
        finally:
            try:
                self.audio.close()
            except Exception:
                pass
