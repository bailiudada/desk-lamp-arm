"""上下文层的单元测试。不需要网络、不需要硬件、不需要云端 key。

跑：``python -m unittest discover -s tests -v``
"""
from __future__ import annotations

import unittest

from lamp_host.brain.context import ContextManager
from lamp_host.brain.brain import Plan, ToolCall
from lamp_host.runtime import Runtime
from unittest.mock import Mock


class TestWorld(unittest.TestCase):
    def test_offline_and_vision_availability(self):
        cm = ContextManager()
        cm.update_world(online=False)
        self.assertIn("设备=离线", cm.state.to_line())
        self.assertFalse(cm.vision_ready)
        cm.set_objects([])
        self.assertTrue(cm.vision_ready)
        self.assertIn("桌面可见=无", cm.state.to_line())
        cm.set_objects([dict(name="杯子", x=12, y=-3, z=0)])
        self.assertIn("杯子(12,-3,0)", cm.state.to_line())
        cm.clear_objects()
        self.assertFalse(cm.vision_ready)

    def test_action_records_are_bounded(self):
        cm = ContextManager()
        for i in range(4):
            rec = cm.note_action("arm.action", {"i": i}, False, "BUSY")
        self.assertIs(cm._actions[-1], rec)
        self.assertIn("BUSY", rec.to_line())
        self.assertEqual([r.args["i"] for r in cm._actions], [1, 2, 3])


class TestEvents(unittest.TestCase):
    def test_hunch_event_updates_posture(self):
        cm = ContextManager()
        cm.note_event("hunch", ["32"])
        self.assertEqual(cm.state.posture, "hunch")

    def test_arm_arrived_updates_pose_and_clears_busy(self):
        cm = ContextManager()
        cm.update_world(busy=True)
        cm.note_event("arm.arrived", ["15.0", "0.0", "10.0", "-40.0"])
        self.assertAlmostEqual(cm.state.arm["x"], 15.0)
        self.assertFalse(cm.state.busy)

    def test_bad_args_do_not_raise(self):
        cm = ContextManager()
        cm.note_event("arm.arrived", ["x", "y"])   # 固件理论上不会发，但别让解析炸掉
        self.assertIsNone(cm.state.arm)

    def test_unknown_event_only_records_name(self):
        cm = ContextManager()
        cm.note_event("whatever", ["1"])
        self.assertEqual(cm.state.last_event, "whatever")


class TestRuntimeDispatch(unittest.TestCase):
    def test_manual_mode_never_guesses_commands(self):
        rt = Runtime({}, with_panel=False, manual_only=True, connect_device=False)
        rt.link = Mock()
        seen = []
        rt.subscribe_turn(seen.append)
        for text in ("亮一点", "点头", "照一下鼠标"):
            plan = rt.on_voice_utterance(text)
            self.assertFalse(plan.calls)
            self.assertIn("手动调试", plan.reply)
            self.assertEqual(seen[-1]["source"], "voice")
            self.assertEqual(seen[-1]["actions"], [])
        self.assertEqual(rt.link.method_calls, [])

    def test_vision_find_uses_world_state(self):
        rt = Runtime({"brain": {}}, with_panel=False, manual_only=True,
                     connect_device=False)
        rt.ctx.set_objects([{"name": "杯子", "x": 10, "y": 2, "z": 0}])
        self.assertEqual(rt._find_object("杯")["x"], 10)

    def test_offline_control_cannot_report_success(self):
        rt = Runtime({}, with_panel=False, connect_device=False)
        for tool in ("light.set", "arm.home"):
            ok, detail = rt._dispatch(tool, {})
            self.assertFalse(ok)
            self.assertIn("未下发", detail)

    def test_unknown_tool_reports_failure(self):
        rt = Runtime({"brain": {}}, with_panel=False, manual_only=True,
                     connect_device=False)
        ok, detail = rt._dispatch("nope", {})
        self.assertFalse(ok)

    def test_incomplete_arm_target_is_not_filled_in(self):
        rt = Runtime({}, with_panel=False, connect_device=False)
        rt.link = Mock()
        ok, detail = rt._dispatch("arm.point_at", {"x": 15, "y": 0})
        self.assertFalse(ok)
        self.assertIn("完整", detail)
        rt.link.pose.assert_not_called()

    def test_bus_no_reply_blocks_fake_success(self):
        rt = Runtime({}, with_panel=False, connect_device=False)
        rt.link = Mock()
        rt.link.servo_bus_alive.return_value = (False, "舵机总线无回包")
        plan = Plan(calls=[ToolCall("arm.action", {"name": "nod"})])
        rt.execute(plan)
        rt.link.action.assert_not_called()
        self.assertFalse(plan._records[0].ok)
        self.assertIn("舵机总线无回包", plan._records[0].detail)

    def test_unknown_arm_action_is_rejected_before_device(self):
        rt = Runtime({}, with_panel=False, connect_device=False)
        rt.link = Mock()
        ok, detail = rt._dispatch("arm.action", {"name": "wave"})
        self.assertFalse(ok)
        self.assertIn("未知动作", detail)
        rt.link.action.assert_not_called()

if __name__ == "__main__":
    unittest.main()
