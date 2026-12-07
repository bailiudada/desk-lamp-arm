import time
import unittest
from contextlib import contextmanager
from unittest.mock import Mock, patch

from lamp_host.link.arm_usb import UsbArm, parse_height_step
from lamp_host.runtime import Runtime


READY = "state=IDLE  pose_known=yes"
POSE = "state=IDLE  pose=(1.9, 1.5, 37.4)cm  pitch=88.6\n  wrist=36.7  ik=OK"
BEFORE = {2: 503, 3: 653, 4: 259, 5: 419, 6: 660}


class TestArmDemo(unittest.TestCase):
    def test_spoken_adjustment_variants(self):
        self.assertEqual(parse_height_step("把机械臂调高一点。"), 1)
        self.assertEqual(parse_height_step("再把机械臂调低一点。"), -1)

    def setUp(self):
        self.arm = UsbArm("TEST")
        self.arm.prepare = Mock()
        self.arm.positions = Mock(return_value=BEFORE)
        self.arm._query = Mock(side_effect=[READY, POSE])
        self.arm._send = Mock()

    def test_voice_without_enable_motion_only_parses(self):
        runtime = Runtime({}, with_panel=False, connect_device=False)

        @contextmanager
        def speech(config, microphone):
            now = time.monotonic()
            yield "请把机械臂抬高一点。", now, now - 0.4

        with patch("lamp_host.runtime.paraformer_config", return_value=("mock", "mock")), \
             patch("lamp_host.runtime.recognize", speech):
            row = runtime.arm_demo(self.arm, None, None)
        self.assertEqual((row["result"], row["height_step_cm"]), ("parsed", 1))
        self.arm._send.assert_not_called()

    def test_motion_requires_acknowledgment_and_servo_change(self):
        self.arm._lines = Mock(return_value=iter(["pose ACCEPTED  ik=OK"]))
        self.arm.positions.side_effect = [BEFORE, {**BEFORE, 4: 270}]
        sent, accepted, observed = self.arm.step_height(1, time.monotonic() + 2)
        self.arm._send.assert_called_once_with("pose 1.9 1.5 38.4 88.6 400")
        self.assertLessEqual(sent, accepted)
        self.assertLessEqual(accepted, observed)

    def test_acknowledgment_timeout_never_resends_motion(self):
        self.arm._lines = Mock(return_value=iter([]))
        with self.assertRaisesRegex(TimeoutError, "未收到主控确认"):
            self.arm.step_height(-1, time.monotonic() + 2)
        self.arm._send.assert_called_once_with("pose 1.9 1.5 36.4 88.6 400")

    def test_bad_pose_and_bad_encoder_block_motion(self):
        self.arm._query.side_effect = ["state=BUSY pose_known=YES", READY]
        with self.assertRaisesRegex(RuntimeError, "未空闲"):
            self.arm.step_height(1, time.monotonic() + 2)
        self.arm.positions.return_value = {**BEFORE, 4: 39}
        with self.assertRaisesRegex(RuntimeError, "超限"):
            self.arm.step_height(1, time.monotonic() + 2)
        self.arm._send.assert_not_called()

    def test_expired_command_cannot_move(self):
        with self.assertRaisesRegex(TimeoutError, "超过两秒"):
            self.arm.step_height(1, time.monotonic() - 1)
        self.arm._send.assert_not_called()

    def test_unrelated_speech_cannot_move(self):
        runtime = Runtime({}, with_panel=False, connect_device=False)
        with self.assertRaises(ValueError):
            runtime.arm_demo(self.arm, "关灯", None, enable_motion=True)
        self.arm._send.assert_not_called()
