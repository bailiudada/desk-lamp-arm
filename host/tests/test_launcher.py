"""总启动入口的命令拼装与设备识别（不碰真串口/网络）。"""
from __future__ import annotations

import unittest

from lamp_host import launcher
from lamp_host.launcher import Device, build_runtime_cmd, build_viewer_cmd, build_vision_cmd, build_voice_cmd, classify_reply


class TestClassifyReply(unittest.TestCase):
    def test_main_controller_banner(self):
        text = "LampArm fw 0.4.0  servo=BUS ids=2..6  baud=115200  L4=17.70\n"
        self.assertEqual(classify_reply(text), "main")

    def test_lamp_board_reply(self):
        self.assertEqual(classify_reply("LAMP ERR\r\n"), "lamp")
        self.assertEqual(classify_reply("LAMP STATE 0 0\n"), "lamp")

    def test_empty_or_unrelated(self):
        self.assertEqual(classify_reply(""), "unknown")
        self.assertEqual(classify_reply("OK ver\n"), "unknown")


class TestCommandBuilders(unittest.TestCase):
    def test_runtime_wifi_uses_reconnecting_tcp_flag(self):
        cmd = build_runtime_cmd("py", device=Device("wifi", "192.168.1.23:8266"))
        self.assertEqual(cmd[:4], ["py", "-X", "utf8", "-m"])
        self.assertIn("--real-brain", cmd)
        self.assertIn("--wifi", cmd)
        self.assertNotIn("--serial", cmd)
        self.assertNotIn("--no-voice", cmd)
        self.assertIn("--no-voice", build_runtime_cmd("py", device=Device("wifi", "h:1"), no_voice=True))

    def test_runtime_serial_overrides_port(self):
        cmd = build_runtime_cmd("py", device=Device("serial", "COM10"))
        self.assertEqual(cmd[cmd.index("--serial") + 1], "COM10")
        self.assertNotIn("--wifi", cmd)

    def test_runtime_offline_does_not_pass_device(self):
        cmd = build_runtime_cmd("py", device=Device("serial", "COM10"), offline=True)
        self.assertIn("--offline", cmd)
        self.assertNotIn("--serial", cmd)

    def test_voice_serial_passes_arm_port(self):
        cmd = build_voice_cmd("py", device=Device("serial", "COM10"), count=5, enable_motion=True)
        self.assertEqual(cmd[cmd.index("--arm-port") + 1], "COM10")
        self.assertEqual(cmd[cmd.index("--count") + 1], "5")
        self.assertIn("--enable-motion", cmd)

    def test_voice_wifi_leaves_arm_port_to_settings(self):
        cmd = build_voice_cmd("py", device=Device("wifi", "192.168.1.23:8266"))
        self.assertNotIn("--arm-port", cmd)
        self.assertNotIn("--wifi", cmd)

    def test_voice_say_single_turn(self):
        cmd = build_voice_cmd("py", device=Device("serial", "COM10"), offline=True, say="把灯开到百分之三十")
        self.assertEqual(cmd[cmd.index("--say") + 1], "把灯开到百分之三十")
        self.assertNotIn("--count", cmd)
        self.assertIn("--offline", cmd)

    def test_vision_command_writes_state_headless(self):
        cmd = build_vision_cmd("py", camera="astra", state="runs/state.json")
        self.assertIn("--no-window", cmd)
        self.assertEqual(cmd[cmd.index("--state") + 1], "runs/state.json")

    def test_viewer_command_serial_only(self):
        cmd = build_viewer_cmd("py", port="COM10", allow_motion=True)
        self.assertEqual(cmd[cmd.index("--port") + 1], "COM10")
        self.assertIn("--allow-motion", cmd)


if __name__ == "__main__":
    unittest.main()