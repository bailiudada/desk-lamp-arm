import json
import unittest
import tempfile
from unittest.mock import patch
from unittest.mock import Mock

from lamp_host.perception import Perception
from lamp_host.runtime import Runtime
from lamp_host.brain.agent import Decision, compile_calls
from tools.arm_viewer.presets import validate_preset, save_preset, load_preset


def reply(*actions):
    body = dict(speech="准备执行", actions=list(actions), feedback="on_failure")
    return {"choices": [{"message": {"content": json.dumps(body)}}]}


def motion(name="builtin.nod", purpose="requested"):
    return dict(tool="play_action", action_id=name, purpose=purpose)


class AgentTests(unittest.TestCase):
    def setUp(self):
        self.rt = Runtime({}, False, False, False)
        self.post = self.rt.brain.primary._post = Mock()
        self.rt.link = Mock(last_ok=True, motion_epoch=0)
        self.rt.link.servo_bus_alive.return_value = (True, "")
        self.rt.refresh_vision = Mock()

    def test_cloud_even_for_simple_commands(self):
        self.post.return_value = reply(motion("builtin.shake"))
        self.rt.on_utterance("点头")
        self.rt.link.action.assert_called_once_with("shake")
        self.assertEqual(
            self.post.call_args.args[0]["response_format"]["type"], "json_schema"
        )

    def test_closed_on_invalid(self):
        for bad in (
            dict(tool="point_at", x=10, y=0, z=5),
            dict(tool="joint"),
            dict(tool="set_light", brightness=True, cct=2),
            dict(tool="set_light", brightness=201, cct=2),
            motion("custom.unknown"),
            motion("builtin.sleep", "expression"),
        ):
            self.post.return_value = reply(motion(), bad)
            self.assertFalse(self.rt.on_utterance("点头").calls)
        self.rt.link.action.assert_not_called()
        self.assertEqual(self.post.call_count, 12)

    @patch("lamp_host.behavior.delay")
    def test_focus_levels(self, delay):
        for value, start, target in [(0,800,0),(400,1,400),(800,400,800),(900,0,900),
                                     ("up",5,400),("up",397,900),("up",850,900),
                                     ("down",402,0),("down",790,400),("down",900,400)]:
            self.post.return_value = reply(dict(tool="set_focus", value=value))
            self.rt.link.read_focus.side_effect = [start, target]
            plan = self.rt.on_utterance("调节聚光")
            self.assertTrue(plan._records[0].ok)
            self.rt.link.preset_focus.assert_called_with(target, max(500, 2*abs(start-target)))
        self.rt.link.light.assert_not_called()

    def test_focus_reject_invalid(self):
        for value in (-1, 1, 200, 801, 901, 400.0, False, "800", None):
            with self.assertRaises(ValueError):
                Decision.model_validate_json(reply(dict(tool="set_focus", value=value))["choices"][0]["message"]["content"])

    @patch("lamp_host.behavior.delay")
    def test_focus_feedback(self, delay):
        self.post.return_value = reply(dict(tool="set_focus", value="up"))
        self.rt.link.read_focus.return_value = 898
        self.assertTrue(self.rt.on_utterance("聚光一点")._records[0].ok)
        self.rt.link.read_focus.return_value = 996
        self.assertFalse(self.rt.on_utterance("聚光一点")._records[0].ok)
        self.rt.link.preset_focus.assert_not_called()
        self.rt.link.read_focus.side_effect = [2, 3]
        plan = self.rt.on_utterance("聚光一点")
        self.assertFalse(plan._records[0].ok)

    def test_read_focus(self):
        from lamp_host.link.device_link import DeviceLink
        device = Mock(last_ok=True)
        device._cmd.return_value = [" servo 2 :    4  (0.0 deg)", " servo 3 : 402"]
        self.assertEqual(DeviceLink.read_focus(device), 4)
        device._cmd.return_value = [" servo 2 : no-reply"]
        with self.assertRaises(RuntimeError):
            DeviceLink.read_focus(device)

    def test_approximate_target_still_moves(self):
        self.rt.ctx.set_objects([dict(name="鼠标",id="8",valid=True,stable=True,x=-30,y=16,z=40)])
        self.post.return_value = reply(dict(tool="point_at", object_id="8"))
        plan = self.rt.on_utterance("照鼠标")
        self.rt.link.pose.assert_called_once()
        self.assertTrue(plan._records[0].ok)
        self.assertIn("近似位姿", plan._records[0].detail)

    def test_stale_object(self):
        self.rt.ctx.set_objects([dict(id="7", name="鼠标", x=25, y=0, z=1, valid=True)])

        def answer(payload):
            scene = json.loads(payload["messages"][1]["content"])
            self.assertNotIn("x", scene["objects"][0])
            self.rt.ctx.clear_objects()
            return reply(dict(tool="point_at", object_id="7"))

        self.post.side_effect = answer
        plan = self.rt.on_utterance("照一下鼠标")
        self.assertFalse(plan._records[0].ok)
        self.rt.link.pose.assert_not_called()

    def test_unknown_id_never_replaced_by_name(self):
        self.rt.ctx.set_objects([dict(id="8", name="鼠标", x=25, y=0, z=1, valid=True)])
        self.post.return_value = reply(dict(tool="point_at", object_id="7"))
        self.assertFalse(self.rt.on_utterance("照一下鼠标").calls)
        self.rt.link.pose.assert_not_called()

    def test_network_error_no_local_command(self):
        self.post.side_effect = TimeoutError()
        self.assertFalse(self.rt.on_utterance("点头").calls)
        self.rt.link.action.assert_not_called()

    def test_reminder_restricted(self):
        for bad in (
            motion("builtin.nod"),
            dict(tool="stop"),
            dict(tool="set_focus", value=400),
            dict(tool="set_light", brightness=50, cct=10),
        ):
            d = Decision.model_validate(
                dict(speech="提醒", actions=[bad], feedback="none")
            )
            with self.assertRaises(ValueError):
                compile_calls(d, {"builtin.nod": {"autonomous": True}}, {}, [], True)

    def test_voice_switch(self):
        self.rt.voice = Mock()
        self.rt.voice._thread.is_alive.side_effect = [True, False]
        self.assertTrue(self.rt.set_continuous(True)["running"])
        self.assertFalse(self.rt.set_continuous(False)["running"])
        self.rt.voice.start.assert_called_once()
        self.rt.voice.stop.assert_called_once()

    def test_preset(self):
        s = dict(x=23, y=0, z=21, pitch=-35.7, light=dict(brightness=55, cct=22))
        p = validate_preset(
            dict(version=2, name="test", metadata={"restore_light": True}, steps=[s])
        )
        self.assertTrue(p["metadata"]["restore_light"])
        self.assertEqual(p["steps"][0]["light"], s["light"])
        with tempfile.TemporaryDirectory() as folder, patch.dict("os.environ", {"LAMP_PRESET_DIR": folder}):
            save_preset(p)
            self.assertEqual(load_preset("test"), p)
        for bri in (0, 100, 101, 200):
            s["light"]["brightness"] = bri
            self.assertEqual(validate_preset(dict(name="test", steps=[s]))["steps"][0]["light"], s["light"])
        for bri, cct in ((201, 22), (0, 101), (1.2, 30), (False, 30)):
            s["light"] = dict(brightness=bri, cct=cct)
            with self.assertRaises(ValueError):
                validate_preset(dict(name="test", steps=[s]))

    def test_event_time_and_cooldown(self):
        p = Perception({"phone": {"after_s": 2}})
        pts = [[10, 10, 1]] * 17
        frame = dict(
            pose=dict(angle=32, head_drop=0.8, landmarks=pts, keypoints_visible=12),
            detections=[dict(name="手机", box=[5, 5, 15, 15])],
        )
        for t in (10000, 10001, 10002):
            p.update(dict(ts=t, **frame))
        self.assertEqual(p.due(10002, True), ["phone"])
        self.assertFalse(p.due(10003, True))
        p.update({})
        self.assertFalse(p.due(10004))
        self.assertEqual(p.state["presence"], "unknown")

    def test_calibrate_and_missing(self):
        p = Perception({})
        p.calibrate()
        for t in range(5):
            p.update(dict(ts=10000 + t, pose=dict(head_drop=0.8)))
        self.assertFalse(p.calibrating)
        self.assertIsNone(p.state["behaviors"]["lean"]["active"])
        self.assertAlmostEqual(p.base["head_drop"], 0.8)

    def test_panel_session_switches_and_trace(self):
        from lamp_host.panel.app import PanelRuntime
        from test_panel import panel_client

        self.rt.link = None
        self.rt.voice = Mock(
            phase="idle",
            last_text="",
            last_reply="",
            last_audio_source="",
            last_error="",
            last_ts=0,
            last_ok=None,
        )
        self.rt.voice._thread.is_alive.return_value = False
        panel = PanelRuntime(self.rt, {})
        self.rt.panel = panel
        client = panel_client(panel)
        try:
            self.assertIn('id="always"', client.get("/").text)
            self.assertFalse(client.get("/api/state").json()["voice"]["running"])
            self.assertEqual(
                client.post(
                    "/api/voice/continuous", json={"enabled": "true"}
                ).status_code,
                422,
            )
            self.rt.voice._thread.is_alive.return_value = True
            self.assertTrue(
                client.post("/api/voice/continuous", json={"enabled": True}).json()[
                    "ok"
                ]
            )
            self.rt.voice._thread.is_alive.return_value = False
            self.assertFalse(
                client.post("/api/voice/continuous", json={"enabled": False}).json()[
                    "running"
                ]
            )
            client.post("/api/reminders", json={"enabled": False})
            self.assertFalse(self.rt.senses.enabled)
            client.post("/api/calibrate-posture")
            self.assertTrue(self.rt.senses.calibrating)
            self.post.return_value = reply()
            self.assertEqual(
                client.post("/api/chat", json={"text": "你好"}).status_code, 200
            )
            trace = client.get("/api/decision").json()
            self.assertNotIn("api_key", json.dumps(trace))
            self.assertEqual(trace["request"]["text"], "你好")
        finally:
            panel.stop()

    def test_live_voice_intent_and_receipt(self):
        self.rt.voice = Mock()
        self.rt.voice.interrupted.return_value = False
        self.rt.voice.announce.return_value = True
        self.post.return_value = reply(motion())
        plan = self.rt.on_utterance("点头", source="voice")
        self.rt.voice.announce.assert_called_once_with("准备执行")
        self.assertEqual(plan.receipt, "")
        self.rt.link.action.assert_called_once_with("nod")

    def test_real_link_sequence_simulated(self):
        from test_link import TestMotionSequence

        case = TestMotionSequence()
        case.setUp()
        self.rt.link = case.link
        self.post.return_value = reply(dict(tool="go_home"), motion("builtin.sajiao"))
        plan = self.rt.on_utterance("回原点再撒个娇")
        self.assertTrue(all(r.ok for r in plan._records))
        self.assertEqual(
            [m for m in case.transport.sent if m.startswith(("action", "home"))],
            ["home 1500", "action shake", "action nod"],
        )

    def test_demo_reminder_speaks_before_nodding(self):
        self.rt.senses.cfg["demo_nod"] = True
        self.rt.senses.due = Mock(return_value=["lean"])
        self.rt.voice = Mock()
        order = Mock()
        order.attach_mock(self.rt.voice.notice, "speech")
        order.attach_mock(self.rt.link.action, "action")
        self.rt.voice.notice.return_value = True
        self.post.return_value = reply()
        self.rt.on_utterance("lean", source="reminder")
        self.assertEqual([call[0] for call in order.mock_calls], ["speech", "action"])
        self.rt.link.action.assert_called_once_with("nod")

    def test_reminder_cancels_if_pose_recovers_during_speech(self):
        self.rt.senses.due = Mock(return_value=["down"])
        def speak_then_recover(text, valid):
            self.assertTrue(valid())
            self.rt.senses.due.return_value = []
            return True
        self.rt.voice = Mock()
        self.rt.voice.notice.side_effect = speak_then_recover
        self.post.return_value = reply(motion(purpose="expression"))
        self.rt.on_utterance("down", source="reminder")
        self.rt.voice.notice.assert_called_once()
        self.rt.link.action.assert_not_called()

    def test_reminder_rechecks_after_request(self):
        self.rt.senses.due = Mock(return_value=[])
        self.post.return_value = reply(motion(purpose="expression"))
        self.rt.on_utterance("lean", source="reminder")
        self.rt.link.action.assert_not_called()

    def test_light_only(self):
        self.post.return_value = reply(dict(tool="set_light", brightness=45, cct=30))
        self.rt.on_utterance("稍微暖一点")
        self.rt.link.light.assert_called_once_with(45, 30)

    def test_light_level_and_percent(self):
        for maximum, value, result in [(100,50,50), (200,50,100), (200,100,200), (200,0,0)]:
            self.rt.panel = Mock()
            self.rt.panel.cache.snapshot.return_value = {"status":{"light":{"bri_max":maximum}}}
            self.post.return_value = reply(dict(tool="set_light_percent", percent=value, cct=60))
            self.rt.on_utterance(f"调到百分之{value}")
            self.rt.link.light.assert_called_with(result, 60)
        for raw in (100, 200):
            self.post.return_value = reply(dict(tool="set_light", brightness=raw, cct=100))
            self.rt.on_utterance(f"亮度{raw}")
            self.rt.link.light.assert_called_with(raw, 100)

    def test_clock_and_stale_detection(self):
        import tempfile
        from pathlib import Path
        from lamp_host.vision.statefile import read_detections

        with tempfile.TemporaryDirectory() as td:
            p = Path(td) / "frame.json"
            p.write_text(
                json.dumps(
                    {
                        "ts": 1000,
                        "detections": [
                            dict(
                                id=7,
                                name="鼠标",
                                x=25,
                                y=0,
                                z=1,
                                valid=True,
                                stable=True,
                                n_points=60,
                                frame="desk",
                                unit="cm",
                            )
                        ],
                    }
                )
            )
            self.assertEqual(read_detections(p, now=1001, frame={})[0]["id"], "7")
            self.assertIsNone(read_detections(p, now=1004, frame={}))
