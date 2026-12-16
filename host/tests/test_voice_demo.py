from contextlib import nullcontext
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
from lamp_host.voice_demo import VoiceDemo, illumination_pose, main, read_detections, run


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
        self.write({"name": "杯子"})
        self.assertIsNone(read_detections(self.path))
        self.write(dict(self.item, frame="camera"))
        self.assertIsNone(read_detections(self.path))
        self.write(dict(self.item, n_points=9))
        self.assertIsNone(read_detections(self.path)[0]["z"])

    def test_approx_coordinates_support_query_but_never_pointing(self):
        # main 视觉引擎当前输出：只有 name/x/y/z，无 frame/unit/valid/n_points，z=0
        self.write({"id": 1, "name": "杯子", "conf": 0.9, "box": [0, 0, 10, 10],
                    "center": [5.0, 5.0], "x": 20.0, "y": -4.0, "z": 0.0})
        objects = read_detections(self.path)
        self.assertEqual(len(objects), 1)
        self.assertTrue(objects[0]["approx"])
        self.assertTrue(objects[0]["valid"])
        reply, result = self.demo.turn("杯子在哪")
        self.assertIn("近似", reply)
        self.assertIn("20.0", reply)
        self.assertTrue(result["tools_ok"])
        self.runtime.execute.assert_called_once()
        self.runtime.execute.reset_mock()
        reply, result = self.demo.turn("把杯子照一下")
        self.assertIn("不能用于照射", reply)
        self.assertFalse(result["tools_ok"])
        self.runtime.execute.assert_not_called()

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

    def test_confirmation_is_required_for_lamp(self):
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

    def test_focus_light_uses_local_preset(self):
        _, result = self.demo.turn("我要专注写代码，光调冷一点亮一点")
        self.link.light.assert_called_once_with(90, 70)
        self.assertTrue(result["tools_ok"])
        self.brain.handle.assert_not_called()

    def test_glare_dims_locally_without_turning_on_a_dark_lamp(self):
        self.demo.brightness = 40
        self.demo.turn("太刺眼了。")
        self.link.light.assert_called_once_with(30, 50)
        self.demo.brightness = 0
        self.demo.turn("太刺眼了")
        self.link.light.assert_called_with(0, 50)
        self.brain.handle.assert_not_called()

    def test_scene_question_or_negation_does_not_change_light(self):
        for text in ("太刺眼了？", "专注阅读，灯光调亮一点？", "不要调亮一点"):
            self.demo.turn(text)
        self.assertFalse(self.link.method_calls)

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

    def run_one(self, recognition, *, offline_voice=False):
        self.demo.enable_motion = False
        args = SimpleNamespace(log=self.path.with_name("test.jsonl"), say=None, count=1,
                               offline=False, offline_voice=offline_voice, mic=None)
        speaker = Mock(last_source="windows")
        speaker.speak.return_value = 12.0
        with patch("builtins.print") as output, \
                patch("lamp_host.voice_demo.configuration", return_value=None) as config, \
                patch("lamp_host.voice_demo.recognize", side_effect=recognition):
            run(self.demo, speaker, args)
        if offline_voice:
            config.assert_not_called()
        self.assertTrue(any("控灯指令确认 1/1" in str(call.args[0]) for call in output.call_args_list))
        return speaker, json.loads(args.log.read_text(encoding="utf-8"))

    def test_offline_launcher_uses_usb_and_local_services(self):
        args = ["--arm-port", "COM8", "--offline-voice", "--count", "5"]
        with patch("lamp_host.voice_demo.Runtime", return_value=self.runtime) as runtime, \
                patch("lamp_host.voice_demo.WindowsSpeaker") as speaker, \
                patch("lamp_host.voice_demo.settings.load", return_value={}), \
                patch("lamp_host.voice_demo.run", return_value=0) as session:
            self.runtime.shutdown = Mock()
            self.assertEqual(main(args), 0)
        self.assertTrue(runtime.call_args.kwargs["stub_brain"])
        self.assertEqual(runtime.call_args.args[0]["device"]["serial_port"], "COM8")
        speaker.assert_called_once_with(natural=False)
        self.assertFalse(session.call_args.args[0].enable_motion)
        self.assertEqual(session.call_args.args[2].count, 5)

    def test_leaves_time_for_bluetooth_playback(self):
        speaker, row = self.run_one([nullcontext(("关灯", 10.5, 10.0))])
        self.assertLessEqual(speaker.speak.call_args.kwargs["cloud_deadline"], 12.0)
        self.assertEqual(row["speech_to_play_ms"], 2000)
        self.assertFalse(row["software_pass"])  # 控灯不能计入 S15 定位轮次

    @patch("lamp_host.voice_demo.recognize_local", return_value=("开灯", 11.0))
    def test_cloud_failure_retries_with_local_speech(self, local):
        speaker, row = self.run_one(RuntimeError("offline"))
        local.assert_called_once_with(None)
        self.link.light.assert_called_once_with(55, 50)
        self.assertEqual(row["asr_source"], "offline_paraformer")
        self.assertEqual(row["speech_to_play_ms"], 1000)
        self.assertLessEqual(speaker.speak.call_args.kwargs["cloud_deadline"], time.monotonic())
        self.brain.handle.assert_not_called()

    @patch("lamp_host.voice_demo.recognize_local", return_value=("调亮一点", 11.0))
    def test_offline_voice_skips_cloud(self, local):
        speaker, row = self.run_one(AssertionError, offline_voice=True)
        local.assert_called_once_with(None)
        self.link.light.assert_called_once_with(10, 50)
        self.assertEqual(row["asr_source"], "offline_paraformer")
        self.assertLessEqual(speaker.speak.call_args.kwargs["cloud_deadline"], time.monotonic())
        self.brain.handle.assert_not_called()

    @patch("lamp_host.voice_demo.recognize_local", side_effect=RuntimeError("no engine"))
    @patch("builtins.input", return_value="关灯")
    def test_asr_outage_keeps_text_reply_local(self, _, local):
        speaker, row = self.run_one(RuntimeError("offline"))
        self.link.light.assert_called_once_with(0, 50)
        self.assertTrue(row["tools_ok"])
        self.assertEqual(row["asr_error"], "offline")
        self.assertIsNone(row["speech_to_play_ms"])
        self.assertEqual(speaker.speak.call_count, 2)
        for call in speaker.speak.call_args_list:
            self.assertLessEqual(call.kwargs["cloud_deadline"], time.monotonic())

    def test_offline_miss_is_counted_without_resending_audio(self):
        from lamp_host.voice.paraformer import NoSpeech

        self.demo.enable_motion = False
        args = SimpleNamespace(log=self.path.with_name("test.jsonl"), say=None, count=2,
                               offline=False, offline_voice=False, mic=None)
        speaker = Mock(last_source="windows")
        speaker.speak.return_value = 12.0
        with patch("builtins.print") as output, \
                patch("lamp_host.voice_demo.configuration", side_effect=RuntimeError("offline")) as cloud, \
                patch("lamp_host.voice_demo.recognize_local", side_effect=[NoSpeech(), ("关灯", 11.0)]):
            run(self.demo, speaker, args)
        cloud.assert_called_once()
        self.link.light.assert_called_once_with(0, 50)
        speaker.speak.assert_called_once()
        self.assertIn("离线口令识别 1/2", output.call_args.args[0])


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
