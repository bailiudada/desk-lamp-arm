"""主线语音线程：百炼 Paraformer 流式听写 + CosyVoice/Windows 本地播报。

和第三周 voice_demo 用的是同一套接口：
* 听写：``paraformer.recognize(configuration(), mic, manual_submit=False)``，
  每次开口建一个 WebSocket 任务，云端做断句（默认静音 700ms 收一句），12 秒没说话算 NoSpeech 重来；
  支持把 settings 里的热词表 vocabulary_id 传给 Paraformer，提升「开灯/点个头」等口令命中率；
* 播报：``WindowsSpeaker(natural=True)``，优先 CosyVoice v3-flash（龙婉），
  3 秒内没合成完或失败才退回 Windows 本地中文语音，``winsound`` 走当前默认输出设备。

原来的 NLS（voice.appkey + RAM AccessKey）主线不再使用，NlsClient 只保留给旧脚本/测试。
"""
from __future__ import annotations

import threading
import time
from typing import Callable

from .paraformer import NoSpeech, VoiceCancelled, recognize
from .speaker import WindowsSpeaker

# 说完到开始播报超过这个窗口就不等云端 CosyVoice 了，直接用本地语音，避免播报拖太久。
# 云端 TTS 实测合成约 0.8s，再加上大模型 0.7~1.0s，1.9s 窗口几乎每轮都会超时退回本地；
# 放到 6s，播报前等待由 WindowsSpeaker 的 3s 合成超时兜底。
_COSY_SPEECH_WINDOW_S = 6.0


class BailianVoicePipeline:
    """一条语音线程。start() 之后靠 stop_event 退出。"""

    def __init__(self, config: tuple[str, str], on_utterance: Callable[[str], object], *,
                 microphone: int | str | None = None, speak_reply: bool = True,
                 natural_tts: bool = True, recognize_fn=None, speaker_factory=None,
                 retry_delay: float = 2.0, asr_kwargs: dict | None = None):
        self.config = config
        self.on_utterance = on_utterance
        self.microphone = microphone
        self.speak_reply = speak_reply
        self.natural_tts = natural_tts
        self._recognize = recognize_fn or recognize
        self._speaker_factory = speaker_factory or WindowsSpeaker
        self.retry_delay = float(retry_delay)
        self.asr_kwargs = dict(asr_kwargs or {})
        self._thread: threading.Thread | None = None
        self._stop = threading.Event()
        self.last_text = ""
        self.last_reply = ""
        self.last_error = ""
        self.last_audio_source = ""
        self.last_ok: bool | None = None
        self.last_ts = 0.0
        self.phase = "stopped"       # listening / thinking / speaking / stopped

    # ---------------- 生命周期 ----------------
    def start(self) -> None:
        if self._thread and self._thread.is_alive():
            return
        self._stop.clear()
        self._thread = threading.Thread(target=self._run, name="voice", daemon=True)
        self._thread.start()

    def stop(self, timeout: float = 2.5) -> None:
        self._stop.set()
        if self._thread:
            self._thread.join(timeout=timeout)

    # ---------------- 内部 ----------------
    def _open_speaker(self):
        if not self.speak_reply:
            return None
        try:
            speaker = self._speaker_factory(natural=self.natural_tts)
            speaker.__enter__()
            return speaker
        except Exception as exc:
            print(f"[voice] 播报器不可用，只做听写：{exc}", flush=True)
            return None

    def _run(self) -> None:
        speaker = self._open_speaker()
        self.phase = "listening"
        print("[voice] 已启动（百炼 Paraformer 流式听写 + CosyVoice/Windows 播报），等一句话…", flush=True)
        errors = 0
        try:
            while not self._stop.is_set():
                try:
                    with self._recognize(self.config, self.microphone, manual_submit=False,
                                         cancel=self._stop, **self.asr_kwargs) as (text, _ready_at, speech_end):
                        pass
                    errors = 0
                except VoiceCancelled:
                    break
                except NoSpeech:
                    errors = 0
                    continue
                except Exception as exc:          # 断网、超时、麦克风打开失败都不该让线程死掉
                    self.last_error = str(exc)
                    errors += 1
                    wait = min(10.0, self.retry_delay * (2 ** min(errors - 1, 3)))
                    print(f"[voice] 听写暂不可用（{exc}），{wait:g} 秒后重试", flush=True)
                    if self._stop.wait(wait):
                        break
                    continue

                text = (text or "").strip()
                if not text:
                    continue
                self.last_text = text
                self.last_ts = time.time()
                self.phase = "thinking"
                print(f"[voice] 听到：{text}", flush=True)

                try:
                    plan = self.on_utterance(text)
                except Exception as exc:      # 决策层挂了也不能让麦克风停
                    self.last_error = str(exc)
                    self.last_ok = False
                    self.last_ts = time.time()
                    self.phase = "listening"
                    print(f"[voice] 处理失败: {exc}", flush=True)
                    continue

                reply = getattr(plan, "reply", "") or ""
                self.last_error = ""
                self.last_ok = True
                self.last_reply = reply
                self.last_ts = time.time()
                if reply and speaker is not None and not self._stop.is_set():
                    self.phase = "speaking"
                    try:
                        # 说完后过了太久（大模型慢/设备等待）就不等云端 CosyVoice，直接本地语音。
                        deadline = None if speech_end is None else speech_end + _COSY_SPEECH_WINDOW_S
                        speaker.speak(reply, cloud_deadline=deadline)
                        self.last_audio_source = getattr(speaker, "last_source", "") or ""
                    except Exception as exc:
                        self.last_error = str(exc)
                        print(f"[voice] 合成/播放失败: {exc}", flush=True)
                self.phase = "listening"
        finally:
            self.phase = "stopped"
            if speaker is not None:
                try:
                    speaker.__exit__(None, None, None)
                except Exception:
                    pass