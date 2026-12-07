import math
import time
import unittest
from contextlib import contextmanager
from unittest.mock import Mock, patch

from lamp_host.link.arm_usb import ARM_MOVES, motion_target, parse_arm_motion
from lamp_host.link.lamp_usb import parse_lamp_command
from lamp_host.panel.__main__ import action
from lamp_host.panel.joint import JointPanel
from lamp_host.voice import paraformer


class TestJointPanel(unittest.TestCase):
    def test_arm_keywords_survive_descriptions(self):
        cases = {
            "拍手写作业时请让机械臂抬高一点方便照亮桌面": "up",
            "机械臂稍稍降低一下，让桌面光线更近": "down",
            "麻烦让这个机械臂从现在的位置向左转一点": "left",
            "把机械臂从这里往右边转一下": "right",
            "机械臂朝左上方挪一下，照着桌角": "upper_left",
            "让机械臂往右上方抬高一点": "upper_right",
            "机械臂对着左下方稍微降低一点": "lower_left",
            "给我把机械臂缓缓向右下方移一点": "lower_right",
            "机械臂把灯头往上转一点点": "pitch_up",
            "让机械臂稍稍低头": "pitch_down",
            "机械臂旋转一下": "left",
        }
        for text, move in cases.items():
            with self.subTest(text=text):
                self.assertEqual(parse_arm_motion(text), move)

    def test_multiple_moves_or_negation_cannot_move(self):
        for command in ("先别让机械臂上升", "机械臂向左再向右", "机械臂抬高然后降低",
                        "机械臂往右上方降低一点", "把机械臂向左转然后关灯",
                        "如果机械臂向右转", "降低灯光亮度"):
            with self.subTest(command=command), self.assertRaises(ValueError):
                parse_arm_motion(command)

    def test_lamp_uses_keywords_with_non_command_words(self):
        self.assertEqual(parse_lamp_command("接下来我要拍视频，请把台灯换暖光，亮度调到三成，谢谢"),
                         {"mode": "warm", "brightness": 30})
        self.assertEqual(parse_lamp_command("我要拍桌角啦，开个海洋灯，照着这张纸"),
                         {"mode": "ocean"})
        self.assertEqual(parse_lamp_command("视频已经结束了，麻烦把台灯关掉，谢谢"),
                         {"brightness": 0})
        for command in ("台灯暖光开到百分之1000，谢谢", "台灯换暖光同时设20%和30%",
                        "不要开暖光灯", "开警示灯同时打开睡眠灯"):
            with self.subTest(command=command), self.assertRaises(ValueError):
                parse_lamp_command(command)

    def test_targets_keep_radius_and_apply_one_step(self):
        pose = (25.7, 8.1, 16, 2.9)
        for move, (yaw, height, pitch) in ARM_MOVES.items():
            with self.subTest(move=move):
                x, y, z, angle = motion_target(pose, move)
                self.assertAlmostEqual(math.hypot(x, y), math.hypot(*pose[:2]))
                self.assertAlmostEqual(math.degrees(math.atan2(y, x) - math.atan2(pose[1], pose[0])), yaw)
                self.assertEqual(z, pose[2] + height)
                self.assertEqual(angle, pose[3] + pitch)

    def test_buttons_and_busy_interlock(self):
        panel = JointPanel()
        panel.arm.move_step = Mock(return_value=(time.monotonic(),) * 3)
        result = action(panel, {"action": "move", "value": "upper_left"})
        self.assertEqual(result["result"], "arm_motion_observed")
        self.assertEqual(panel.arm.move_step.call_args.args[0], "upper_left")
        for bad in ({"action": "move", "value": "raw serial"},
                    {"action": "brightness", "value": 110}, {"action": "brightness", "value": True}):
            with self.assertRaises(ValueError):
                action(panel, bad)
        with panel.commands:
            self.assertEqual(action(panel, {"action": "move", "value": "right"})["result"], "failed")
        panel.arm.move_step.assert_called_once()

    def test_voice_reconnects_and_dispatches_one_final_command(self):
        panel = JointPanel()
        panel.execute = Mock()
        tries = 0

        @contextmanager
        def fake_recognize(_, mic, *, manual_submit, cancel, on_listening):
            nonlocal tries
            tries += 1
            if tries == 1:
                raise paraformer.VoiceConnectionTimeout("网络中断")
            on_listening()
            yield "海洋灯", time.monotonic(), None
            cancel.set()

        with (patch.object(paraformer, "configuration", return_value=("mock", "mock")),
              patch.object(paraformer, "recognize", fake_recognize),
              patch.object(panel.voice_stop, "wait", return_value=False)):
            panel._listen()
        self.assertEqual(tries, 2)
        panel.execute.assert_called_once()
        self.assertEqual(panel.execute.call_args.args, ("voice", "海洋灯"))
        self.assertEqual(panel.status()["voice"]["phase"], "off")
