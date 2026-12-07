"""S02 骨架的单元测试：驼背判定的时间语义是重点。

这些规则一旦定错，演示时要么一直不提醒、要么一直提醒，非常显眼。
"""
from __future__ import annotations

import unittest

from lamp_host.vision.base import (Detection, HunchMonitor, NullDetector,
                                   detections_to_ctx, pixel_to_desk)


class TestHunchMonitor(unittest.TestCase):
    def test_not_hunched_until_hold_time(self):
        m = HunchMonitor(angle_deg=25, hold_s=3.0, cooldown_s=30)
        self.assertFalse(m.update(30, now=0.0))      # 刚开始计时
        self.assertFalse(m.update(30, now=2.9))
        self.assertTrue(m.update(30, now=3.0))       # 满 3 秒才提醒

    def test_sitting_up_resets_timer(self):
        m = HunchMonitor(angle_deg=25, hold_s=3.0)
        m.update(30, now=0.0)
        m.update(30, now=2.0)
        m.update(10, now=2.5)                        # 坐直了
        self.assertFalse(m.update(30, now=3.5))      # 重新计时，不该立刻提醒
        self.assertTrue(m.update(30, now=6.5))

    def test_no_person_counts_as_upright(self):
        m = HunchMonitor(hold_s=1.0)
        m.update(40, now=0.0)
        self.assertFalse(m.update(None, now=0.9))    # 人走了，清零
        self.assertFalse(m.hunched)

    def test_cooldown_prevents_repeat(self):
        m = HunchMonitor(hold_s=1.0, cooldown_s=10)
        m.update(40, now=0.0)                        # 开始计时
        self.assertTrue(m.update(40, now=1.0))       # 第一次提醒
        self.assertFalse(m.update(40, now=2.0))      # 冷却中
        self.assertFalse(m.update(40, now=5.0))
        self.assertTrue(m.update(40, now=11.0))      # 冷却结束
        self.assertEqual(m.count, 2)

    def test_first_alert_not_eaten_by_cooldown(self):
        # 上电时人已经驼着：alerted_once=False，第一句提醒必须发出去
        m = HunchMonitor(hold_s=1.0, cooldown_s=30)
        m.update(40, now=100.0)                      # 计时起点，不是提醒点
        self.assertTrue(m.update(40, now=101.0))

    def test_threshold_boundary(self):
        m = HunchMonitor(angle_deg=25, hold_s=1.0)
        self.assertFalse(m.update(24.9, now=0.0))
        self.assertFalse(m.update(24.9, now=5.0))
        self.assertFalse(m.update(25.0, now=5.0))    # 刚好到线，重新开始计时
        self.assertTrue(m.update(25.0, now=6.0))

    def test_reset(self):
        m = HunchMonitor(hold_s=1.0)
        m.update(40, now=1.0)
        m.reset()
        self.assertFalse(m.alerted_once)
        self.assertFalse(m.hunched)


class TestDetectorStubs(unittest.TestCase):
    def test_null_detector(self):
        self.assertEqual(NullDetector().detect(None), [])

    def test_detection_to_dict_rounds(self):
        d = Detection("杯子", conf=0.87654, x=12.345, y=-3.2, z=0)
        out = d.to_dict()
        self.assertEqual(out["conf"], 0.877)
        self.assertEqual(out["x"], 12.3)
        self.assertEqual(out["name"], "杯子")

    def test_detections_to_ctx_shape(self):
        rows = detections_to_ctx([Detection("键盘", x=1, y=2, z=0)])
        self.assertEqual(set(rows[0]), {"name", "conf", "x", "y", "z"})


class TestPixelMapping(unittest.TestCase):
    def test_center_bottom_maps_near_origin(self):
        x, y = pixel_to_desk(320, 360, 640, 360, span_cm=40, near_cm=5)
        self.assertAlmostEqual(x, 5.0)               # 画面下沿 = 最近的边
        self.assertAlmostEqual(y, 0.0)               # 水平居中

    def test_left_half_is_positive_y(self):
        _, y = pixel_to_desk(160, 180, 640, 360)
        self.assertGreater(y, 0)                     # 画面左 = 固件 +y

    def test_far_edge_is_deeper(self):
        near, _ = pixel_to_desk(320, 360, 640, 360, span_cm=40, near_cm=5)
        far, _ = pixel_to_desk(320, 0, 640, 360, span_cm=40, near_cm=5)
        self.assertGreater(far, near)

    def test_degenerate_frame_size(self):
        self.assertEqual(pixel_to_desk(10, 10, 0, 0), (0.0, 0.0))


if __name__ == "__main__":
    unittest.main()
