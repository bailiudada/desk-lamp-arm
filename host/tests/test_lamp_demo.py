import time
import unittest
from contextlib import contextmanager
from unittest.mock import Mock, patch

from lamp_host.brain.llm import DashScopeBrain
from lamp_host.link.lamp_usb import UsbLamp, parse_lamp_command
from lamp_host.runtime import Runtime
from lamp_host.voice.nls import NlsClient
from lamp_host.voice.paraformer import open_websocket


class TestLampDemo(unittest.TestCase):
    def setUp(self):
        self.runtime = Runtime({}, with_panel=False, connect_device=False)
        self.lamp = UsbLamp("TEST")
        self.port = Mock()
        self.lamp.port = self.port

    def test_paraformer_to_lamp_ack(self):
        self.port.readline.side_effect = [
            b"LAMP STATE 60 0\n", b"LAMP STATE 60 0\n", b"LAMP OK 60 15\n",
        ]

        @contextmanager
        def fake_recognition(config, microphone):
            now = time.monotonic()
            yield "把灯调暖一点。", now, now - 0.3

        with patch("lamp_host.runtime.paraformer_config", return_value=("unused", "unused")), \
             patch("lamp_host.runtime.recognize", fake_recognition):
            row = self.runtime.lamp_demo(self.lamp, None, None)
        self.assertEqual((row["result"], row["brightness"], row["warmth"]), ("lamp_ack", 60, 15))
        self.assertGreaterEqual(row["speech_end_to_lamp_ack_estimate_ms"], 300)
        self.port.write.assert_called_with(b"SET 60 15\r\n")

    def test_missing_or_wrong_set_reply_cannot_succeed(self):
        for ack in (b"", b"LAMP OK 40 1\n"):
            with self.subTest(ack=ack):
                responses = iter([b"LAMP STATE 60 0\n", b"LAMP STATE 60 0\n", ack])
                self.port.readline.side_effect = lambda: next(responses, b"")
                with self.assertRaises((TimeoutError, RuntimeError)):
                    self.runtime.lamp_demo(self.lamp, "把灯亮度调到40%", None)

    def test_arm_command_never_changes_lamp(self):
        self.port.readline.return_value = b"LAMP STATE 60 0\n"
        with self.assertRaises(ValueError):
            self.runtime.lamp_demo(self.lamp, "把机械臂抬高一点", None)
        self.port.write.assert_called_once_with(b"GET\r\n")

    def test_cool_command_accepts_observed_asr_transcript(self):
        self.assertEqual(parse_lamp_command("钓冷一点。"), {"cct_step": -15})

    def test_spoken_light_settings(self):
        self.assertEqual(parse_lamp_command("把灯开到20%的亮度。"), {"brightness": 20})
        self.assertEqual(parse_lamp_command("把灯调为10%的亮度。"), {"brightness": 10})
        self.assertEqual(parse_lamp_command("把灯调成暖光灯。"), {"mode": "warm"})
        with self.assertRaises(ValueError):
            parse_lamp_command("把灯开到120%的亮度。")

    def test_spoken_modes_and_percentages(self):
        for phrase, args in (
            ("调成正常白光，亮度调到百分之百。", {"mode": "white", "brightness": 100}),
            ("换暖光，开到三成吧", {"mode": "warm", "brightness": 30}),
            ("给我开一个小夜灯，亮度百分之二十五！", {"mode": "night", "brightness": 25}),
            ("请把夜光灯调到百分之零", {"mode": "night", "brightness": 0}),
            ("白光灯开到６０％的亮度", {"mode": "white", "brightness": 60}),
            ("暖光亮度0%", {"mode": "warm", "brightness": 0}),
            ("切换到呼吸模式", {"mode": "breath"}),
            ("亮度调到百分之一", {"brightness": 1}),
            ("把灯调亮到百分之九十九", {"brightness": 99}),
            ("百分之二十", {"brightness": 20}),
            ("三成", {"brightness": 30}),
        ):
            with self.subTest(phrase=phrase):
                self.assertEqual(parse_lamp_command(phrase), args)

    def test_reject_out_of_range_or_unintended_lamp_actions(self):
        for phrase in (
            "夜灯开到101%", "白光开到-1%", "呼吸灯调到50%", "不要打开暖光灯",
            "把暖光开到50%然后抬高机械臂", "暖光还是白光比较好",
        ):
            with self.subTest(phrase=phrase), self.assertRaises(ValueError):
                parse_lamp_command(phrase)

    def test_scene_keywords_and_natural_phrases(self):
        for phrase, args in (
            ("彩虹呼吸", {"mode": "rainbow"}),
            ("来个彩色呼吸灯", {"mode": "rainbow"}),
            ("给我来点海洋馆的感觉", {"mode": "ocean"}),
            ("我想要一个蓝色渐变海洋馆级氛围灯", {"mode": "ocean"}),
            ("蓝色渐变三成", {"mode": "ocean", "brightness": 30}),
            ("红色警示灯", {"mode": "warning"}),
            ("把台灯切到红灯警示模式", {"mode": "warning"}),
            ("开个紫色渐变入睡灯", {"mode": "sleep"}),
            ("助眠灯亮度百分之十五", {"mode": "sleep", "brightness": 15}),
        ):
            with self.subTest(phrase=phrase):
                self.assertEqual(parse_lamp_command(phrase), args)
        for phrase in (
            "别开警示灯", "打开海洋灯然后让机械臂下降", "彩虹呼吸灯开到50%",
            "我觉得海洋馆挺漂亮的", "海洋灯和紫色入睡灯",
        ):
            with self.subTest(phrase=phrase), self.assertRaises(ValueError):
                parse_lamp_command(phrase)

    def test_firmware_acknowledges_each_new_scene(self):
        for phrase, mode, brightness in (
            ("打开七彩呼吸", "rainbow", 60),
            ("海洋灯开到百分之四十", "ocean", 40),
            ("警示灯", "warning", 85),
            ("睡眠灯", "sleep", 35),
        ):
            with self.subTest(phrase=phrase):
                self.port.readline.side_effect = [
                    b"LAMP STATE 0 0\n", f"LAMP MODE {mode} {brightness} 0\n".encode(),
                ]
                row = self.runtime.lamp_demo(self.lamp, phrase, None)
                self.assertEqual((row["result"], row["mode"], row["brightness"]),
                                 ("lamp_ack", mode, brightness))
                self.port.write.assert_called_with(f"MODE {mode} {brightness}\r\n".encode())

    def test_mode_selection_and_followup_brightness(self):
        self.port.readline.side_effect = [
            b"LAMP STATE 0 0\n", b"LAMP MODE night 20 100\n",
            b"LAMP STATE 20 100\n", b"LAMP STATE 20 100\n", b"LAMP OK 80 100\n",
        ]
        mode = self.runtime.lamp_demo(self.lamp, "开个小夜灯", None)
        adjusted = self.runtime.lamp_demo(self.lamp, "亮度调到百分之八十", None)
        self.assertEqual((mode["result"], mode["mode"], mode["brightness"]),
                         ("lamp_ack", "night", 20))
        self.assertEqual(adjusted["brightness"], 80)
        self.assertEqual([call.args[0] for call in self.port.write.call_args_list],
                         [b"GET\r\n", b"MODE night 20\r\n", b"GET\r\n", b"GET\r\n", b"SET 80 100\r\n"])

    def test_mode_requires_matching_firmware_ack(self):
        for ack in (b"LAMP MODE warm 21 100\n", b"LAMP ERR\n", b"LAMP MODE night 20 100\n"):
            with self.subTest(ack=ack), self.assertRaises((TimeoutError, RuntimeError)):
                responses = iter([b"LAMP STATE 0 0\n", ack])
                self.port.readline.side_effect = lambda: next(responses, b"")
                self.runtime.lamp_demo(self.lamp, "暖光灯开到20%", None)

    def test_breathing_starts_and_off_command_can_stop_it(self):
        self.port.readline.side_effect = [
            b"LAMP STATE 0 0\n", b"LAMP MODE breath 35 100\n",
            b"LAMP STATE 35 100\n", b"LAMP STATE 35 100\n", b"LAMP BREATH\n",
            b"LAMP STATE 35 100\n", b"LAMP STATE 35 100\n", b"LAMP OK 0 100\n",
        ]
        row = self.runtime.lamp_demo(self.lamp, "呼吸灯", None)
        self.assertEqual(row["mode"], "breath")
        with self.assertRaisesRegex(RuntimeError, "固定亮度变化"):
            self.runtime.lamp_demo(self.lamp, "把灯调到30%", None)
        off = self.runtime.lamp_demo(self.lamp, "关灯", None)
        self.assertEqual(off["brightness"], 0)
        self.port.write.assert_called_with(b"SET 0 100\r\n")


class TestAliyunOnly(unittest.TestCase):
    def test_reject_non_alibaba_destinations(self):
        with self.assertRaises(ValueError):
            DashScopeBrain({"provider": "openai"})
        with self.assertRaises(ValueError):
            DashScopeBrain({"base_url": "https://dashscope.aliyuncs.com.example.com/compatible-mode/v1"})
        with self.assertRaises(ValueError):
            NlsClient({"gateway": "http://nls-gateway-cn-shanghai.aliyuncs.com"})
        with self.assertRaises(ValueError):
            open_websocket(None, "wss://example.com/api-ws/v1/inference", "fake")

    def test_ali_cloud_business_space_is_allowed(self):
        base = "https://workspace.cn-beijing.maas.aliyuncs.com/compatible-mode/v1"
        self.assertEqual(DashScopeBrain({"base_url": base}).endpoint, base + "/chat/completions")
