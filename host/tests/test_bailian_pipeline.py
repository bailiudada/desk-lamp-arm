"""主线语音管线（百炼流式听写 + CosyVoice/Windows 播报）的回归测试。"""
from __future__ import annotations

import sys
import unittest
from contextlib import contextmanager
from types import SimpleNamespace
from unittest.mock import patch

from lamp_host.voice.bailian_pipeline import BailianVoicePipeline
from lamp_host.voice.paraformer import NoSpeech, VoiceCancelled, VoiceConnectionTimeout


class FakeRecognize:
    """按脚本逐轮返回 (text, ready_at, speech_end) 或抛异常。"""

    def __init__(self, script):
        self.script = list(script)
        self.calls = []

    def __call__(self, config, microphone=None, *, manual_submit=True, cancel=None, on_listening=None):
        item = self.script.pop(0) if self.script else VoiceCancelled("stop")
        self.calls.append({"config": config, "microphone": microphone,
                           "manual_submit": manual_submit, "cancel": cancel})

        @contextmanager
        def cm():
            if isinstance(item, BaseException):
                raise item
            yield item
        return cm()


class FakeSpeaker:
    instances = []

    def __init__(self, *, natural=False):
        self.natural = natural
        self.spoken = []
        self.entered = False
        self.exited = False
        self.last_source = "cosyvoice"
        FakeSpeaker.instances.append(self)

    def __enter__(self):
        self.entered = True
        return self

    def __exit__(self, *_):
        self.exited = True

    def speak(self, text, *, cloud_deadline=None):
        self.spoken.append((text, cloud_deadline))
        return 0.0


class BailianVoicePipelineTests(unittest.TestCase):
    def test_push_waits_for_microphone_and_submits_once(self):
        phases = []

        @contextmanager
        def recognize_once(*args, on_listening, **kwargs):
            phases.append(pipe.phase)
            on_listening()
            phases.append(pipe.phase)
            yield "你好", 1.0, None

        def handle(text):
            phases.append(pipe.phase)
            self.assertEqual(text, "你好")
            return SimpleNamespace(reply="你好呀")

        pipe = BailianVoicePipeline(("url", "key"), handle,
                                    recognize_fn=recognize_once, speaker_factory=FakeSpeaker)
        result = pipe.listen_once()
        self.assertEqual(phases, ["connecting", "listening", "thinking"])
        self.assertEqual(pipe.phase, "idle")
        self.assertTrue(result["ok"])
        self.assertEqual(FakeSpeaker.instances[0].spoken, [("你好呀", None)])

    def setUp(self):
        FakeSpeaker.instances = []

    def _pipeline(self, script, on_utterance, **kw):
        rec = FakeRecognize(script)
        p = BailianVoicePipeline(("wss://x/api-ws/v1/inference", "k"), on_utterance,
                                 recognize_fn=rec, speaker_factory=FakeSpeaker, retry_delay=0, **kw)
        return p, rec

    def test_recognizes_then_runs_callback_and_speaks_reply(self):
        seen = []
        p, rec = self._pipeline([("把灯开到百分之三十", 10.0, 10.5)], lambda text: None)

        def on_text(text):
            seen.append(text)
            return SimpleNamespace(reply="已下发亮度百分之30。")

        p.on_utterance = on_text
        p._run()
        self.assertEqual(seen, ["把灯开到百分之三十"])
        self.assertEqual(rec.calls[0]["manual_submit"], False)
        self.assertEqual(rec.calls[0]["microphone"], None)
        self.assertEqual(p.last_text, "把灯开到百分之三十")
        sp = FakeSpeaker.instances[0]
        self.assertTrue(sp.entered and sp.exited)
        self.assertEqual(sp.natural, True)
        self.assertEqual(sp.spoken, [("已下发亮度百分之30。", 10.5 + 6.0)])
        self.assertEqual(p.last_audio_source, "cosyvoice")

    def test_no_speech_and_connection_error_do_not_stop_listening(self):
        script = [NoSpeech("没说话"), VoiceConnectionTimeout("超时"), ("关灯", 20.0, None)]
        p, rec = self._pipeline(script, lambda text: SimpleNamespace(reply="已关灯。"))
        p._run()
        self.assertEqual(len(rec.calls), 4)   # 3 次脚本 + 末尾自动 VoiceCancelled 收尾
        self.assertEqual(p.last_text, "关灯")
        # speech_end 缺失时 cloud_deadline=None，让 CosyVoice 正常等 1.35s
        self.assertEqual(FakeSpeaker.instances[0].spoken, [("已关灯。", None)])

    def test_stop_during_listening_exits_quietly(self):
        p, rec = self._pipeline([VoiceCancelled("stop")], lambda text: SimpleNamespace(reply=""))
        p._run()
        self.assertEqual(len(rec.calls), 1)
        self.assertEqual(p.last_text, "")
        self.assertTrue(FakeSpeaker.instances[0].exited)

    def test_callback_error_does_not_kill_voice_thread(self):
        def boom(_text):
            raise ValueError("brain down")
        p, rec = self._pipeline([("你好", 0.0, None)], boom)
        # 回调抛错后继续下一轮；给第二轮 VoiceCancelled 让循环退出
        rec.script.append(VoiceCancelled("stop"))
        p._run()
        self.assertEqual(p.last_error, "brain down")
        self.assertEqual(FakeSpeaker.instances[0].spoken, [])
        self.assertTrue(FakeSpeaker.instances[0].exited)

    def test_speak_reply_false_skips_speaker(self):
        p, rec = self._pipeline([("关灯", 0.0, None)], lambda text: SimpleNamespace(reply="已关灯。"),
                                speak_reply=False)
        p._run()
        self.assertEqual(FakeSpeaker.instances, [])
        self.assertEqual(p.last_text, "关灯")


class RuntimeBuildVoiceTests(unittest.TestCase):
    def test_missing_key_disables_voice_without_raising(self):
        from lamp_host.runtime import Runtime
        rt = Runtime({"voice": {"speak_reply": True}}, with_panel=False, connect_device=False)
        with patch("lamp_host.runtime.paraformer_config", side_effect=RuntimeError("未找到百炼密钥")):
            self.assertIsNone(rt._build_voice())

    def test_uses_bailian_pipeline_and_mic_settings(self):
        from lamp_host.runtime import Runtime
        cfg = {"voice": {"speak_reply": True, "natural_tts": True, "mic": "2"}, "audio": {"usb_device": None}}
        rt = Runtime(cfg, with_panel=False, connect_device=False)
        check = unittest.mock.Mock()
        fake_sd = SimpleNamespace(check_input_settings=check)
        # 注入假 sounddevice，CI 的 host job 没装这个包，不能直接 patch("sounddevice...")
        with patch("lamp_host.runtime.paraformer_config", return_value=("wss://h/api-ws/v1/inference", "k")), \
                patch.dict(sys.modules, {"sounddevice": fake_sd}), \
                patch("lamp_host.runtime.BailianVoicePipeline") as cls:
            voice = rt._build_voice()
        self.assertIs(voice, cls.return_value)
        check.assert_called_once_with(device=2, channels=1, dtype="int16", samplerate=16000)
        cls.assert_called_once_with(("wss://h/api-ws/v1/inference", "k"), rt.on_voice_utterance,
                                    microphone=2, speak_reply=True, natural_tts=True,
                                    asr_kwargs=dict(model="qwen-audio-3.1-asr-flash-streaming",
                                                    hotwords=rt._voice_hotwords,
                                                    on_model=rt._asr_event,
                                                    max_sentence_silence=1500))

    def test_hotword_vocabulary_is_forwarded_to_recognize(self):
        seen = {}

        class Rec(FakeRecognize):
            def __call__(self, config, microphone=None, *, manual_submit=True,
                         cancel=None, on_listening=None, **kw):
                seen.update(kw)
                return super().__call__(config, microphone, manual_submit=manual_submit,
                                        cancel=cancel, on_listening=on_listening)

        p = BailianVoicePipeline(("wss://x/api-ws/v1/inference", "k"),
                                 lambda text: SimpleNamespace(reply="好。"),
                                 recognize_fn=Rec([("点个头", 0.0, None)]),
                                 speaker_factory=FakeSpeaker, retry_delay=0,
                                 asr_kwargs={"vocabulary_id": "vocab-test",
                                             "max_sentence_silence": 700})
        p._run()
        self.assertEqual(seen, {"vocabulary_id": "vocab-test", "max_sentence_silence": 700})
        self.assertEqual(p.last_text, "点个头")

    def test_mic_open_failure_disables_voice(self):
        from lamp_host.runtime import Runtime
        rt = Runtime({"voice": {}}, with_panel=False, connect_device=False)
        fake_sd = SimpleNamespace(check_input_settings=unittest.mock.Mock(side_effect=OSError("no mic")))
        with patch("lamp_host.runtime.paraformer_config", return_value=("wss://h/api-ws/v1/inference", "k")), \
                patch.dict(sys.modules, {"sounddevice": fake_sd}):
            self.assertIsNone(rt._build_voice())


if __name__ == "__main__":
    unittest.main()
