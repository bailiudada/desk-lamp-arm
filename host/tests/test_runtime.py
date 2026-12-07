"""工具分发的回归测试：坐标不完整时绝不下发给设备。"""
from __future__ import annotations

import unittest

from lamp_host.runtime import Runtime


class FakeLink:
    def __init__(self):
        self.calls: list[tuple] = []
        self.last_ok = True

    def pose(self, *args):
        self.calls.append(args)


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


if __name__ == "__main__":
    unittest.main()
