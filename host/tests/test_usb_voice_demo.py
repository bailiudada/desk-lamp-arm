import io
import json
import time
import unittest
from contextlib import contextmanager, redirect_stdout
from unittest.mock import Mock, patch

from lamp_host.link.arm_usb import UsbArm
from lamp_host.link.lamp_usb import UsbLamp
from lamp_host.runtime import Runtime
from lamp_host.voice.paraformer import NoSpeech, VoiceConnectionTimeout


class TestUsbVoiceDemo(unittest.TestCase):
    def setUp(self):
        self.runtime = Runtime({}, with_panel=False, connect_device=False)
        self.lamp = Mock(spec=UsbLamp)
        self.lamp.port = object()
        self.lamp.adjust.return_value = (60, 0)
        self.arm = Mock(spec=UsbArm)
        now = time.monotonic()
        self.arm.step_height.return_value = (now, now, now)

    def test_same_window_alternates_devices_and_recovers_from_silence(self):
        phrases = iter(("白光开到百分之六十。", NoSpeech(), "把机械臂抬高一点。",
                        VoiceConnectionTimeout(), "关灯。", "结束演示。"))

        @contextmanager
        def speech(config, microphone, *, manual_submit):
            self.assertFalse(manual_submit)
            text = next(phrases)
            if isinstance(text, (NoSpeech, VoiceConnectionTimeout)):
                raise text
            now = time.monotonic()
            yield text, now, now - 0.3

        output = io.StringIO()
        with patch("lamp_host.runtime.paraformer_config", return_value=("mock", "mock")), \
             patch("lamp_host.runtime.recognize", speech), patch("lamp_host.runtime.time.sleep"), redirect_stdout(output):
            self.runtime.usb_voice_demo(self.lamp, self.arm, None, enable_motion=True)
        self.assertIn("正在重新连接", output.getvalue())
        rows = [json.loads(line) for line in output.getvalue().splitlines() if line.startswith("{")]
        self.assertEqual([row["device"] for row in rows], ["lamp", "arm", "lamp"])
        self.assertEqual(rows[0]["mode"], "white")
        self.assertEqual([call.args[0] for call in self.lamp.adjust.call_args_list],
                         [{"mode": "white", "brightness": 60}, {"brightness": 0}])
        self.assertEqual(self.arm.step_height.call_count, 1)
        self.assertEqual(self.arm.step_height.call_args.args[0], 1)

    def test_continuous_connection_timeouts_stop_after_two_retries(self):
        with (
            patch("lamp_host.runtime.paraformer_config", return_value=("mock", "mock")),
            patch("lamp_host.runtime.recognize", side_effect=VoiceConnectionTimeout()) as speech,
            patch("lamp_host.runtime.time.sleep"),
            redirect_stdout(io.StringIO()),
        ):
            with self.assertRaisesRegex(VoiceConnectionTimeout, "连续三次"):
                self.runtime.usb_voice_demo(self.lamp, self.arm, None, enable_motion=True)
        self.assertEqual(speech.call_count, 3)
        self.arm.step_height.assert_not_called()

    def test_arm_requires_motion_opt_in(self):
        row = self.runtime.usb_demo_utterance(self.lamp, self.arm, "降低一点", time.monotonic(), None, False)
        self.assertEqual((row["device"], row["result"]), ("arm", "parsed"))
        self.arm.step_height.assert_not_called()
        self.lamp.adjust.assert_not_called()

    def test_combined_sentence_cannot_trigger_either_device(self):
        with self.assertRaises(ValueError):
            self.runtime.usb_demo_utterance(self.lamp, self.arm, "调亮一点然后抬高一点",
                                            time.monotonic(), None, True)
        self.arm.step_height.assert_not_called()
        self.lamp.adjust.assert_not_called()

    def test_device_checks_report_each_connection_independently(self):
        self.lamp.prepare.return_value = (0, 0)
        self.arm.check.side_effect = TimeoutError("机械臂未回复")
        state = self.runtime.usb_demo_check(self.lamp, self.arm)
        self.assertEqual(state["lamp"], {"brightness": 0, "warmth": 0})
        self.assertIn("error", state["arm"])
