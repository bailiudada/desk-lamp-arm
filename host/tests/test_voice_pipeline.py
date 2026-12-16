import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch

from lamp_host.voice.pipeline import VoicePipeline


class VoicePipelineTests(unittest.TestCase):
    silence = b"\x00\x00" * 480
    speech = b"\x00\x10" * 480

    def setUp(self):
        self.audio = Mock(sample_rate=16000)
        self.pipeline = VoicePipeline(self.audio, Mock(), Mock(), Mock(),
                                      min_ms=60, silence_ms=60)

    def test_discards_short_noise_and_keeps_mid_sentence_pause(self):
        s, v = self.silence, self.speech
        self.audio.read.side_effect = [s, v, s, s, v, s, v, s, s]
        self.assertIsNone(self.pipeline._collect_utterance(30))
        self.assertEqual(self.pipeline._collect_utterance(30), v + s + v + s + s)

    @patch("lamp_host.voice.pipeline.play_wav")
    def test_recovers_from_asr_error_without_replaying_a_command(self, play):
        p = self.pipeline
        self.audio.read.side_effect = [self.speech, self.speech, self.silence, self.silence] * 2
        p.asr.asr.side_effect = [TimeoutError("offline"), " 关灯 "]
        p.on_utterance.return_value = SimpleNamespace(reply="已关灯")
        p.tts.tts.return_value = b"wav"
        play.side_effect = lambda *_: p.stop()
        p._run()
        p.on_utterance.assert_called_once_with("关灯")
        p.tts.tts.assert_called_once_with("已关灯")
        play.assert_called_once_with(b"wav", 16000)
        self.audio.close.assert_called_once()
