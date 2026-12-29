"""工具分发的回归测试：坐标不完整时绝不下发给设备。"""
from __future__ import annotations

import json
import os
from pathlib import Path
import tempfile
import time
import unittest
from unittest.mock import patch

from lamp_host.brain.brain import Plan, ToolCall
from lamp_host.runtime import Runtime
from tools.arm_viewer.kinematics import WorldPose, inverse
from lamp_host.aim import plan_pose


class TestRuntimeConfig(unittest.TestCase):
    def test_cli_config_reaches_standalone_preset_library(self):
        from lamp_host.config import settings
        from lamp_host.runtime import main
        from tools.arm_viewer.bridge import pose_bounds
        hotspot = settings.DEFAULT_PATH.with_name("settings.hotspot.yaml")
        with patch.dict(os.environ, {"LAMP_CFG": str(settings.DEFAULT_PATH)}), \
                patch("lamp_host.runtime.Runtime") as runtime, patch("lamp_host.runtime.signal.signal"):
            main(["--cfg", str(hotspot), "--offline", "--no-panel", "--no-voice"])
            self.assertEqual(pose_bounds(), pose_bounds(runtime.call_args.args[0]))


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

    def __init__(self):
        self.history = []
        self.trace = {}

    def decide(self, rt, text, events):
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


def check_legal(case, calls):
    case.assertEqual(len(calls), 1)
    x, y, z, pitch = calls[0]
    case.assertTrue(inverse(WorldPose(x, y, round(z - 12, 1), pitch)).ok)
    for val, (lo, hi) in zip(calls[0], TestPointAtClamp.BOUNDS.values()):
        case.assertTrue(lo <= val <= hi)


class TestPointAt(unittest.TestCase):
    def setUp(self):
        self.rt = Runtime({}, with_panel=False, connect_device=False)
        self.rt.link = FakeLink()

    def test_missing_axis_is_rejected_without_moving(self):
        ok, detail = self.rt._dispatch("arm.point_at", {"x": 10, "y": 2})
        self.assertFalse(ok)
        self.assertIn("完整的 x、y、z", detail)
        self.assertEqual(self.rt.link.calls, [])

    def test_complete_axes_get_reachable_pose(self):
        ok, _ = self.rt._dispatch("arm.point_at", {"x": 10, "y": 2, "z": 8})
        self.assertTrue(ok)
        check_legal(self, self.rt.link.calls)


class TestPointAtClamp(unittest.TestCase):
    """照射目标与灯头位姿分离，并按实际传输精度检查逆解。"""

    BOUNDS = {"x": [0, 37.0], "y": [-37.0, 37.0], "z": [10, 34.2],
              "pitch": [-77.3, 0]}

    def setUp(self):
        self.rt = Runtime({"safety": {"pose_bounds": self.BOUNDS}},
                          with_panel=False, connect_device=False)
        self.rt.link = FakeLink()

    def test_desk_object_illuminated_from_above(self):
        self.rt.ctx.set_objects([{"name": "鼠标", "x": 3.8, "y": 29.9, "z": -0.3}])
        ok, detail = self.rt._dispatch("arm.point_at", {"target": "鼠标"})
        self.assertTrue(ok)
        check_legal(self, self.rt.link.calls)
        self.assertIn("预计光轴偏差", detail)

    def test_outside_workspace_uses_approximate_pose(self):
        ok, detail = self.rt._dispatch(
            "arm.point_at", {"x": 99, "y": -99, "z": 50, "pitch": -90})
        self.assertTrue(ok)
        check_legal(self, self.rt.link.calls)
        self.assertIn("近似位姿", detail)

    def test_bottle_from_real_log(self):
        import math
        self.rt.ctx.set_objects([{"name": "瓶子", "x": 2.2, "y": 37.7, "z": 10.4}])
        ok, detail = self.rt._dispatch("arm.point_at", {"target": "瓶子"})
        self.assertTrue(ok, detail)
        check_legal(self, self.rt.link.calls)
        x, y, z, pitch = self.rt.link.calls[0]
        self.assertGreater(z, 10.4)
        scale = 1 + (10.4-z)/math.tan(math.radians(pitch))/math.hypot(x,y)
        self.assertLess(math.hypot(x*scale-2.2, y*scale-37.7), 0.2)

    def test_screen_alias_and_no_invented_target(self):
        self.rt.ctx.set_objects([{"name":"显示器", "x":27, "y":2, "z":30}])
        self.assertIsNotNone(self.rt._find_object("屏幕"))
        self.assertIsNone(self.rt._find_object("瓶子"))

    def test_manual_pose_preserves_exact_or_adjusts_unreachable(self):
        settings = dict(height=12, bounds=self.BOUNDS, illuminate=False)
        p = (23, 0, 21, -35.7)
        self.assertEqual(plan_pose(*p, **settings).pose, p)
        check_legal(self, [plan_pose(2.2,37,10.4,-40, **settings).pose])

    def test_failed_motion_replaces_success_reply(self):
        self.rt.link.last_ok = False
        self.rt.link.last_error = "OUT_OF_REACH"
        self.rt.brain = FakeBrain()
        self.rt.brain.decide = lambda *_: Plan(
            [ToolCall("arm.point_at", {"x": 30, "y": 0, "z": 6})], "照过去了")
        self.rt.brain.feedback_text = lambda result, fallback: fallback
        plan = self.rt.on_utterance("照一下")
        self.assertNotIn("照过去了", plan.reply)
        self.assertIn("OUT_OF_REACH", plan._records[0].detail)
        self.assertNotIn("OUT_OF_REACH", plan.reply)

    def test_non_finite_coordinate_is_rejected_without_moving(self):
        ok, detail = self.rt._dispatch(
            "arm.point_at", {"x": float("nan"), "y": 2, "z": 20})
        self.assertFalse(ok)
        self.assertIn("有限数字", detail)
        self.assertEqual(self.rt.link.calls, [])


class TestVisionHonesty(unittest.TestCase):
    """视觉没接进来时，报错必须说"未接入"，不能说"没看到"。

    这两句对模型的效果完全不同：说"没看到"，模型会如实转述成"桌上没有杯子"——
    而杯子就在桌上，只是视觉没接线。日志里那句报错看着还挺合理，最难查。
    """

    def setUp(self):
        self.rt = Runtime({}, with_panel=False, connect_device=False)
        self.rt.link = FakeLink()

    def test_no_vision_before_first_frame(self):
        self.assertFalse(self.rt.ctx.vision_ready)
        self.assertIn("视觉未接入", self.rt.ctx.state.to_line())

    def test_empty_frame_is_different_from_no_vision(self):
        self.rt.ctx.set_objects([])
        self.assertTrue(self.rt.ctx.vision_ready)
        self.assertIn("桌面可见=无", self.rt.ctx.state.to_line())

    def test_cloud_gets_id_instead_of_raw_coordinates(self):
        from lamp_host.brain.agent import objects
        self.rt.ctx.set_objects([dict(id="cup", name="杯子", x=22, y=-8, z=6, valid=True)])
        item, = objects(self.rt)
        self.assertEqual(item["id"], "cup")
        self.assertTrue(set(item).isdisjoint({"x", "y", "z"}))

    def test_point_at_by_name_refuses_without_vision(self):
        ok, detail = self.rt._dispatch("arm.point_at", {"target": "杯子"})
        self.assertFalse(ok)
        self.assertIn("未接入", detail)
        self.assertEqual(self.rt.link.calls, [])      # 关键：不许瞎动

    def test_point_at_by_name_uses_scene_coordinates(self):
        self.rt.ctx.set_objects([{"name": "杯子", "x": 22.0, "y": -8.0, "z": 6.0}])
        ok, _ = self.rt._dispatch("arm.point_at", {"target": "杯子"})
        self.assertTrue(ok)
        check_legal(self, self.rt.link.calls)


class TestVisionStateFile(unittest.TestCase):
    """runtime 轮询视觉 state 文件：接入坐标、过期即断、近似坐标只能查不能照。"""

    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.path = Path(directory.name) / "state.json"
        self.rt = Runtime({"vision": {"state": str(self.path)}},
                          with_panel=False, connect_device=False)
        self.rt.link = FakeLink()

    def write(self, detections, age=0.0):
        payload = {"ts": time.time() - age, "detections": detections}
        self.path.write_text(json.dumps(payload, ensure_ascii=False), encoding="utf-8")

    def depth_item(self, **over):
        item = dict(name="杯子", frame="desk", unit="cm", valid=True, n_points=60,
                    mode="depth", x=22.0, y=-8.0, z=6.0)
        item.update(over)
        return item

    def test_missing_state_file_keeps_vision_not_connected(self):
        self.assertFalse(self.rt.refresh_vision())
        self.assertFalse(self.rt.ctx.vision_ready)

    def test_fresh_state_file_feeds_objects_to_world_state(self):
        self.write([self.depth_item()])
        self.assertTrue(self.rt.refresh_vision())
        self.assertTrue(self.rt.ctx.vision_ready)
        self.assertIn("杯子(22,-8,6)", self.rt.ctx.state.to_line())
        self.assertFalse(self.rt._find_object("杯子").get("approx"))

    def test_stale_state_file_clears_objects(self):
        self.write([self.depth_item()], age=6.0)
        self.assertFalse(self.rt.refresh_vision())
        self.assertFalse(self.rt.ctx.vision_ready)
        self.assertEqual(self.rt.ctx.state.objects, [])

    def test_stale_file_after_fresh_clears_previous_objects(self):
        self.write([self.depth_item()])
        self.assertTrue(self.rt.refresh_vision())
        self.write([self.depth_item()], age=6.0)
        self.assertFalse(self.rt.refresh_vision())
        self.assertEqual(self.rt.ctx.state.objects, [])

    def test_approx_object_can_be_queried_but_not_pointed_by_name(self):
        self.write([{"name": "杯子", "x": 20.0, "y": -4.0, "z": 0.0}])
        self.assertTrue(self.rt.refresh_vision())
        self.assertTrue(self.rt._find_object("杯子")["approx"])
        self.assertIn("未标定", self.rt.ctx.state.to_line())
        ok, detail = self.rt._dispatch("arm.point_at", {"target": "杯子"})
        self.assertFalse(ok)
        self.assertIn("不能用于照射", detail)
        self.assertEqual(self.rt.link.calls, [])

    def test_approx_coordinates_copied_into_point_at_are_rejected(self):
        self.write([{"name": "杯子", "x": 20.0, "y": -4.0, "z": 0.0}])
        self.rt.refresh_vision()
        ok, detail = self.rt._dispatch("arm.point_at",
                                       {"x": 20.0, "y": -4.0, "z": 0.0})
        self.assertFalse(ok)
        self.assertIn("近似", detail)
        self.assertEqual(self.rt.link.calls, [])

    def test_depth_object_can_be_pointed_by_name(self):
        self.write([self.depth_item()])
        self.rt.refresh_vision()
        ok, _ = self.rt._dispatch("arm.point_at", {"target": "杯子"})
        self.assertTrue(ok)
        check_legal(self, self.rt.link.calls)

    def test_on_utterance_refreshes_before_brain_reads_world(self):
        self.write([self.depth_item()])
        seen = {}

        class PeekBrain(FakeBrain):
            def decide(inner, rt, text, events):
                seen["text"] = rt.ctx.state.to_line()
                return Plan(reply="看到了")

        self.rt.brain = PeekBrain()
        self.rt.on_utterance("桌上有啥")
        self.assertIn("杯子", seen["text"])
        self.assertIn("(22,-8,6)", seen["text"])


if __name__ == "__main__":
    unittest.main()
