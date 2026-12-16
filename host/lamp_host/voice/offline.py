"""本机 Paraformer 中文控灯。音频仅在内存中处理。"""

from functools import lru_cache
from pathlib import Path
import time

from .paraformer import NoSpeech
from .pipeline import rms_of


_MODEL = Path(__file__).resolve().parents[2] / "models" / "sherpa-onnx-paraformer-zh-small-2024-03-09"
COMMANDS = (
    "开灯", "关灯", "打开台灯", "关闭台灯", "亮一点", "暗一点", "调亮一点", "调暗一点",
    "把灯调亮一点", "把灯调暗一点", "调冷一点", "调暖一点", "太刺眼了",
    "换成暖光", "换成白光", "打开小夜灯", "切换到海洋灯", "打开呼吸灯", "退出",
) + tuple(
    start + "百分之" + amount
    for start in ("开灯", "把灯开到", "调到")
    for amount in ("十", "二十", "三十", "四十", "五十", "六十", "七十", "八十", "九十", "一百")
)


def match_command(text: str) -> str:
    # 仅接受整句匹配，不能从「别开灯」中截取「开灯」。
    text = text.strip().replace(" ", "").replace("掉", "调").replace("开耕百分之", "开灯百分之")
    text = text.replace("案一点", "暗一点").replace("按一点", "暗一点")
    if text == "关东":
        text = "关灯"
    if text not in COMMANDS:
        raise NoSpeech("未匹配明确的离线口令")
    return text


@lru_cache(maxsize=1)
def _recognizer():
    try:
        import sherpa_onnx
    except ImportError as exc:
        raise RuntimeError("未安装 sherpa-onnx 离线识别依赖") from exc
    model, tokens = _MODEL / "model.int8.onnx", _MODEL / "tokens.txt"
    if not model.is_file() or not tokens.is_file():
        raise RuntimeError(f"缺少本地语音模型或词表，请检查 {_MODEL}")
    return sherpa_onnx.OfflineRecognizer.from_paraformer(
        paraformer=str(model), tokens=str(tokens), num_threads=3)


def _decode(engine, pcm: bytes) -> str:
    try:
        import numpy as np
    except ImportError as exc:
        raise RuntimeError("离线语音缺少 NumPy") from exc

    stream = engine.create_stream()
    stream.accept_waveform(16000, np.frombuffer(pcm, dtype="<i2").astype(np.float32) / 32768)
    engine.decode_stream(stream)
    return match_command(stream.result.text)


def recognize_local(microphone=None):
    import sounddevice as audio

    engine = _recognizer()
    rate = 16000
    block = rate // 25
    frames = []
    first_voice = last_voice = voiced = 0
    try:
        with audio.RawInputStream(device=microphone, samplerate=rate, channels=1,
                                  dtype="int16", blocksize=block, latency="low") as stream:
            print("离线收音中，请说「开灯」「调亮一点」「关灯」等口令，最多 12 秒。", flush=True)
            start = time.monotonic()
            for _ in range(12 * 25):
                if time.monotonic() - start >= 12:
                    raise NoSpeech("收音超时")
                pcm, overflow = stream.read(block)
                if overflow:
                    raise NoSpeech("麦克风采集溢出")
                frames.append(bytes(pcm))
                if rms_of(frames[-1]) >= 0.012:
                    if not voiced:
                        first_voice = len(frames) - 1
                    voiced += 1
                    last_voice = len(frames)
                elif last_voice and len(frames) - last_voice >= 12:
                    if voiced >= 3:
                        break
                    voiced = last_voice = 0
            else:
                raise NoSpeech("未收到完整口令")
    except audio.PortAudioError as exc:
        raise RuntimeError("无法打开麦克风，请检查 Windows 输入设备") from exc
    pcm = b"".join(frames[max(0, first_voice - 8):])
    try:
        text = _decode(engine, pcm)
    except NoSpeech as exc:
        duration = (last_voice - first_voice) * block * 1000 // rate
        peak = max(map(rms_of, frames[first_voice:last_voice]))
        raise NoSpeech(f"{exc}（语音段 {duration} ms，最高帧 RMS {peak:.3f}）") from None
    return text, start + last_voice * block / rate
