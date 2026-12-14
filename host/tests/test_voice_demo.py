import json
from pathlib import Path
import tempfile
import time
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from lamp_host.brain.brain import Plan, ToolCall
from lamp_host.brain.context import ContextManager
from lamp_host.voice.speaker import WindowsSpeaker
from lamp_host.voice_demo import VoiceDemo, illumination_pose, read_detections


class VoiceDemoTests(unittest.TestCase):
    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.path = Path(directory.name) / "state.json"
        self.item = dict(name="杯子", frame="desk", unit="cm", valid=True, n_points=60,
                         x=20.0, y=-4.0, z=7.0)
        self.brain = Mock(primary=object(), degraded=False)
        self.brain.handle.return_value = Plan([ToolCall("arm.point_at", {"x": 999})])
        self.link = Mock(last_ok=True)
        self.runtime = SimpleNamespace(ctx=ContextManager(), brain=self.brain, link=self.link,
                                       execute=Mock(return_value=["✓ vision.find", "✓ arm.point_at"]))
        self.demo = VoiceDemo(self.runtime, self.path, enable_motion=True)

    def write(self, *items, delay=0):
        self.path.write_text(json.dumps(dict(ts=time.time() - delay, detections=items)), encoding="utf-8")

    def test_rejects_stale_or_legacy_coordinates(self):
        self.write(self.item, delay=6)
        self.assertIsNone(read_detections(self.path))
        self.write({"name": "杯子", "x": 20, "y": 0, "z": 0})
        self.assertIsNone(read_detections(self.path))
        self.write(dict(self.item, n_points=9))
        self.assertIsNone(read_detections(self.path)[0]["z"])

    def test_insufficient_point_cloud_is_reported_without_motion(self):
        self.write(dict(self.item, n_points=9))
        reply, result = self.demo.turn("把杯子照一下")
        self.assertIn("有效点云不足", reply)
        self.assertFalse(result["tools_ok"])
        context = self.brain.handle.call_args.args[1]
        self.assertIn("杯子(坐标不可用)", context.history[0]["content"])
        self.runtime.execute.assert_not_called()

    def test_motion_aims_from_above_using_current_visual_measurement(self):
        self.write(self.item)
        reply, result = self.demo.turn("把杯子照一下")
        calls = self.runtime.execute.call_args.args[0].calls
        self.assertEqual([c.name for c in calls], ["vision.find", "arm.point_at"])
        self.assertEqual(calls[1].args, illumination_pose(self.item))
        self.assertEqual(calls[1].args["z"], 15)
        self.assertLess(calls[1].args["x"], self.item["x"])
        self.assertTrue(result["tools_ok"])
        self.assertIn("接受", reply)

    def test_negated_or_ambiguous_target_never_moves(self):
        self.write(self.item)
        self.demo.turn("不要照杯子")
        self.runtime.execute.assert_not_called()
        self.write(self.item, dict(self.item, x=25))
        self.demo.turn("把杯子照一下")
        self.runtime.execute.assert_not_called()

    def test_confirmation_is_required_for_ring(self):
        self.link.last_ok = False
        _, result = self.demo.turn("开启海洋灯")
        self.link.light_mode.assert_called_once_with("ocean", 70)
        self.assertFalse(result["tools_ok"])
        self.assertIsNone(self.demo.scene)

    def test_offline_lamp_and_scene_brightness_use_main_controller(self):
        self.demo.turn("开启海洋灯")
        self.demo.turn("亮度调到百分之四十")
        self.demo.turn("关灯")
        self.assertEqual([row.args for row in self.link.light_mode.call_args_list],
                         [("ocean", 70), ("ocean", 40)])
        self.link.light.assert_called_once_with(0, 100)
        self.brain.handle.assert_not_called()

    def test_no_motion_switch_blocks_pose(self):
        self.demo.enable_motion = False
        self.write(self.item)
        _, result = self.demo.turn("把杯子照一下")
        self.assertEqual([c.name for c in self.runtime.execute.call_args.args[0].calls], ["vision.find"])
        self.assertFalse(result["tools_ok"])

    def test_unhandled_text_uses_exact_model_reply(self):
        self.brain.handle.return_value = Plan(reply="你好，我能帮你控制这盏灯。")
        reply, _ = self.demo.turn("你能做什么")
        self.assertEqual(reply, self.brain.handle.return_value.reply)


class SpeakerTests(unittest.TestCase):
    @patch.object(WindowsSpeaker, "synthesize", return_value=b"local wav")
    @patch("lamp_host.voice.speaker._cosyvoice_wav", return_value=b"cloud wav")
    def test_cloud_voice_and_local_fallback(self, cloud, local):
        speaker = WindowsSpeaker(natural=True)
        self.assertEqual(speaker._prepare_audio("开灯", None), b"cloud wav")
        self.assertEqual(speaker.last_source, "cosyvoice")
        local.assert_not_called()

        cloud.side_effect = OSError("offline")
        speaker = WindowsSpeaker(natural=True)
        self.assertEqual(speaker._prepare_audio("开灯", None), b"local wav")
        self.assertEqual(speaker.last_source, "windows")
        local.assert_called_once_with("开灯")

    @patch.object(WindowsSpeaker, "synthesize", return_value=b"local wav")
    @patch("lamp_host.voice.speaker._cosyvoice_wav")
    def test_deadline_and_offline_skip_cloud(self, cloud, local):
        self.assertEqual(WindowsSpeaker(natural=True)._prepare_audio("开灯", time.monotonic() - 1),
                         b"local wav")
        self.assertEqual(WindowsSpeaker()._prepare_audio("开灯", None), b"local wav")
        cloud.assert_not_called()
