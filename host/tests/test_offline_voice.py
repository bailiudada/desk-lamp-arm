from types import SimpleNamespace
import unittest
from unittest.mock import MagicMock, patch

from lamp_host.voice.lamp import parse_voice_lamp
from lamp_host.voice.offline import COMMANDS, match_command, recognize_local
from lamp_host.voice.paraformer import NoSpeech


class OfflineVoiceTests(unittest.TestCase):
    def test_only_correct_lamp_homophones_for_whole_commands(self):
        for spoken, expected in [("把灯掉亮一点", "把灯调亮一点"), ("调案一点", "调暗一点"),
                                 ("掉到百分之三十", "调到百分之三十")]:
            self.assertEqual(match_command(spoken), expected)
        for spoken in ("别调亮一点", "不要开灯", "关灯吗", "不要关灯", "我说的是开灯", "抬高一点", "你好", ""):
            with self.assertRaises(NoSpeech):
                match_command(spoken)

    def test_guan_dong_alias_only_matches_an_entire_off_command(self):
        for word in ("关东", "关 东", "关灯", "关闭台灯"):
            self.assertEqual(parse_voice_lamp(match_command(word)), {"brightness": 0})
        for phrase in ("不要关东", "别关东", "关东吗", "关东煮", "我说的是关东", "关东一点"):
            with self.assertRaises(NoSpeech):
                match_command(phrase)

    def test_vocabulary_only_contains_lamp_requests_and_exit(self):
        for word in COMMANDS:
            if word != "退出":
                with self.subTest(word=word):
                    self.assertTrue(parse_voice_lamp(word))

    def capture(self, levels):
        stream = MagicMock()
        stream.read.side_effect = [(value.to_bytes(2, "little") * 640, False) for value in levels]
        audio = SimpleNamespace(RawInputStream=MagicMock(), PortAudioError=RuntimeError)
        audio.RawInputStream.return_value.__enter__.return_value = stream
        with patch.dict("sys.modules", sounddevice=audio), patch("builtins.print"), \
                patch("lamp_host.voice.offline.time.monotonic", return_value=0):
            return recognize_local()

    @patch("lamp_host.voice.offline._recognizer")
    @patch("lamp_host.voice.offline._decode", return_value="开灯")
    def test_ignores_click_and_trims_long_silence_before_command(self, decoder, engine):
        text, end = self.capture([1500] + [0] * 160 + [1000] * 15 + [0] * 12)
        self.assertEqual(text, "开灯")
        self.assertAlmostEqual(end, 176 * 0.04)
        self.assertLess(len(decoder.call_args.args[1]), 2 * 16000 * 2)

    @patch("lamp_host.voice.offline._recognizer")
    @patch("lamp_host.voice.offline._decode", side_effect=NoSpeech("未匹配明确的离线口令"))
    def test_rejection_reports_voice_duration_and_level(self, decoder, engine):
        with self.assertRaisesRegex(NoSpeech, "未匹配.*200 ms.*0.031"):
            self.capture([0] * 10 + [1000] * 5 + [0] * 12)

    @patch("lamp_host.voice.offline._recognizer")
    @patch("lamp_host.voice.offline._decode")
    def test_silence_and_truncated_command_do_not_reach_decoder(self, decoder, engine):
        for levels in ([0] * 300, [0] * 290 + [1000] * 10):
            with self.assertRaises(NoSpeech):
                self.capture(levels)
        decoder.assert_not_called()
