"""工具分发的回归测试：坐标不完整时绝不下发给设备。"""
from __future__ import annotations

import unittest

from lamp_host.brain.brain import Plan, ToolCall
from lamp_host.runtime import Runtime


class FakeLink:
    def __init__(self):
        self.calls: list[tuple] = []
        self.last_ok = True

    def pose(self, *args):
        self.calls.append(args)

    def light(self, *args):
        self.calls.append(args)


class FakeBrain:
    """假装是一个可用的云端大脑，用来验证回复不会被工具回执替换。"""

    primary = object()
    degraded = False

    def handle(self, text, snapshot):
        return Plan(calls=[ToolCall("light.set", {"brightness": 50})],
                    reply="好的，给你调亮一点")


class TestOnUtterance(unittest.TestCase):
    def test_model_reply_is_not_replaced_by_tool_notes(self):
        rt = Runtime({}, with_panel=False, connect_device=False)
        rt.link = FakeLink()
        rt.brain = FakeBrain()
        plan = rt.on_utterance("调亮一点")
        self.assertEqual(plan.reply, "好的，给你调亮一点")
        self.assertEqual(rt.link.calls, [(50, 50)])


class TestPointAt(unittest.TestCase):
    def setUp(self):
        self.rt = Runtime({}, with_panel=False, connect_device=False)
        self.rt.link = FakeLink()

    def test_missing_axis_is_rejected_without_moving(self):
        ok, detail = self.rt._dispatch("arm.point_at", {"x": 10, "y": 2})
        self.assertFalse(ok)
        self.assertIn("完整的 x、y、z", detail)
        self.assertEqual(self.rt.link.calls, [])

    def test_complete_axes_are_forwarded_with_pitch_default(self):
        ok, _ = self.rt._dispatch("arm.point_at", {"x": 10, "y": 2, "z": 8})
        self.assertTrue(ok)
        self.assertEqual(self.rt.link.calls, [(10, 2, 8, -40)])


class TestVisionHonesty(unittest.TestCase):
    """视觉没接进来时，报错必须说"未接入"，不能说"没看到"。

    这两句对模型的效果完全不同：说"没看到"，模型会如实转述成"桌上没有杯子"——
    而杯子就在桌上，只是视觉没接线。日志里那句报错看着还挺合理，最难查。
    """

    def setUp(self):
        self.rt = Runtime({}, with_panel=False, connect_device=False)
        self.rt.link = FakeLink()

    def test_find_reports_not_connected_before_any_push(self):
        ok, detail = self.rt._dispatch("vision.find", {"item": "杯子"})
        self.assertFalse(ok)
        self.assertIn("未接入", detail)
        self.assertNotIn("没有 杯子", detail)

    def test_find_says_missing_when_scene_is_really_empty(self):
        self.rt.ctx.set_objects([])
        ok, detail = self.rt._dispatch("vision.find", {"item": "杯子"})
        self.assertFalse(ok)
        self.assertIn("没有 杯子", detail)

    def test_find_returns_coordinates_when_vision_has_data(self):
        self.rt.ctx.set_objects([{"name": "杯子", "x": 22.0, "y": -8.0, "z": 6.0}])
        ok, detail = self.rt._dispatch("vision.find", {"item": "杯子"})
        self.assertTrue(ok)
        self.assertIn("(22, -8, 6)", detail)

    def test_point_at_by_name_refuses_without_vision(self):
        ok, detail = self.rt._dispatch("arm.point_at", {"target": "杯子"})
        self.assertFalse(ok)
        self.assertIn("未接入", detail)
        self.assertEqual(self.rt.link.calls, [])      # 关键：不许瞎动

    def test_point_at_by_name_uses_scene_coordinates(self):
        self.rt.ctx.set_objects([{"name": "杯子", "x": 22.0, "y": -8.0, "z": 6.0}])
        ok, _ = self.rt._dispatch("arm.point_at", {"target": "杯子"})
        self.assertTrue(ok)
        self.assertEqual(self.rt.link.calls, [(22.0, -8.0, 6.0, -40)])


if __name__ == "__main__":
    unittest.main()
