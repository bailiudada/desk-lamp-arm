"""S02 骨架的单元测试：驼背判定的时间语义是重点。

这些规则一旦定错，演示时要么一直不提醒、要么一直提醒，非常显眼。
"""
from __future__ import annotations

import json
import os
import shutil
import unittest
import uuid
from pathlib import Path

from lamp_host.vision import statefile
from lamp_host.vision.depth import (DeskCalibration, DepthFrame, Intrinsics,
                                    camera_point, desk_point, sample_depth)
from lamp_host.vision.scene import describe_scene, fallback_action
from lamp_host.vision.base import (Detection, HunchMonitor, NullDetector,
                                   detections_to_ctx, pixel_to_desk)

try:                                    # CI 不装 numpy，深度用例整体跳过
    import numpy as np
except ModuleNotFoundError:             # pragma: no cover
    np = None
from lamp_host.vision.posture import (estimate as posture_estimate,
                                      head_drop_ratio, torso_tilt_deg)
from lamp_host.vision.track import BoxTracker, iou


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


def _keypoints(shoulders=((320, 200), (400, 200)),
               hips=((330, 400), (390, 400)), nose=(360, 150)):
    pts = [[0.0, 0.0, 0.0] for _ in range(17)]
    pts[0] = [nose[0], nose[1], 0.9]
    pts[5] = [shoulders[0][0], shoulders[0][1], 0.9]
    pts[6] = [shoulders[1][0], shoulders[1][1], 0.9]
    pts[11] = [hips[0][0], hips[0][1], 0.9]
    pts[12] = [hips[1][0], hips[1][1], 0.9]
    return pts


class TestPosture(unittest.TestCase):
    def test_upright_is_zero(self):
        self.assertEqual(torso_tilt_deg(_keypoints()), 0.0)

    def test_hunched_angle_matches_geometry(self):
        # 肩中点相对髋中点前移 (100, -180)，atan(100/180) ≈ 29.1°
        kpts = _keypoints(shoulders=((420, 220), (500, 220)))
        self.assertAlmostEqual(torso_tilt_deg(kpts), 29.1, delta=0.1)

    def test_missing_hips_returns_none(self):
        kpts = _keypoints()
        kpts[11][2] = 0.05
        kpts[12][2] = 0.05
        self.assertIsNone(torso_tilt_deg(kpts))

    def test_shoulder_below_hip_is_rejected(self):
        kpts = _keypoints(shoulders=((320, 500), (400, 500)))
        self.assertIsNone(torso_tilt_deg(kpts))

    def test_head_drop_ratio(self):
        # 鼻子到肩线 50px，肩宽 80px → 0.625
        self.assertAlmostEqual(head_drop_ratio(_keypoints()), 0.625, places=2)

    def test_estimate_visible_count(self):
        out = posture_estimate(_keypoints())
        self.assertEqual(out["keypoints_visible"], 5)   # 只有鼻/肩/髋给到 0.9
        self.assertEqual(out["torso_tilt_deg"], 0.0)


class TestTracker(unittest.TestCase):
    def test_iou_bounds(self):
        self.assertEqual(iou((0, 0, 10, 10), (0, 0, 10, 10)), 1.0)
        self.assertEqual(iou((0, 0, 10, 10), (20, 20, 30, 30)), 0.0)

    def test_id_stable_for_moving_box(self):
        t = BoxTracker(iou_thr=0.3)
        self.assertEqual(t.update([((0, 0, 100, 100), "杯子")]), [1])
        self.assertEqual(t.update([((5, 5, 105, 105), "杯子")]), [1])

    def test_new_object_gets_new_id(self):
        t = BoxTracker(iou_thr=0.3)
        t.update([((0, 0, 100, 100), "杯子")])
        self.assertEqual(t.update([((500, 500, 600, 600), "键盘")]), [2])


class TestVisionEnginePayload(unittest.TestCase):
    class _FakeFrame:
        """引擎只用 frame.shape，不需要真 numpy 图（CI 不装 numpy）。"""

        shape = (480, 640, 3)

    class _FakeDetector:
        def __init__(self, dets):
            self.dets = dets
            self.closed = False

        def detect(self, frame):
            return self.dets

        def close(self):
            self.closed = True

    class _FakePose:
        def __init__(self, angle):
            self.angle = angle

        def estimate(self, frame):
            if self.angle is None:
                return None
            return {"angle": self.angle, "landmarks": [[100, 100, 0.9]] * 17,
                    "box": [0, 0, 10, 10], "conf": 0.9, "keypoints": None}

        def close(self):
            pass

    def _engine(self, angle=30.0):
        from lamp_host.vision.engine import VisionEngine
        dets = [Detection("杯子", 0.9, box=(100, 100, 200, 200), x=21.4, y=7.8)]
        eng = VisionEngine({}, detector=self._FakeDetector(dets),
                           pose=self._FakePose(angle))
        return eng, self._FakeFrame()

    def test_payload_shape_and_serializable(self):
        import json
        eng, frame = self._engine()
        p = eng.process(frame, now=0.0)
        self.assertEqual(p["frame"], {"width": 640, "height": 480})
        d = p["detections"][0]
        self.assertEqual(d["name"], "杯子")
        self.assertEqual(d["id"], 1)
        self.assertEqual(d["box"], [100, 100, 200, 200])
        self.assertEqual(d["center"], [150.0, 150.0])
        self.assertEqual(p["pose"]["status"], "hunch")
        self.assertTrue(p["pose"]["present"])
        json.dumps(p)                                # 必须可序列化

    def test_alert_after_hold_time(self):
        eng, frame = self._engine()
        self.assertFalse(eng.process(frame, now=0.0)["pose"]["alert"])
        self.assertTrue(eng.process(frame, now=3.0)["pose"]["alert"])

    def test_same_box_keeps_id(self):
        eng, frame = self._engine()
        self.assertEqual(eng.process(frame, now=0.0)["detections"][0]["id"], 1)
        self.assertEqual(eng.process(frame, now=0.1)["detections"][0]["id"], 1)

    def test_no_person_is_unknown_and_resets(self):
        eng, frame = self._engine(angle=None)
        p = eng.process(frame, now=0.0)
        self.assertIsNone(p["pose"])
        self.assertFalse(eng.hunch.hunched)



class TestSceneDescribe(unittest.TestCase):
    def _payload(self, *, present=True, status="upright", angle=8.0, items=None):
        return {
            "frame": {"width": 640, "height": 480},
            "detections": list(items or []),
            "pose": ({"present": True, "status": status, "angle": angle}
                     if present else None),
        }

    def test_mentions_pose_and_items_with_coords(self):
        p = self._payload(items=[{"name": "书", "x": 12.0, "y": 4.0},
                                 {"name": "杯子", "x": 21.4, "y": 7.8}])
        s = describe_scene(p)
        self.assertIn("坐直", s)
        self.assertIn("书", s)
        self.assertIn("x=12cm", s)
        self.assertIn("杯子", s)

    def test_no_person_and_no_items(self):
        s = describe_scene(self._payload(present=False))
        self.assertIn("没人", s)
        self.assertIn("没识别到物品", s)

    def test_item_without_coords_still_named(self):
        s = describe_scene(self._payload(items=[{"name": "键盘"}]))
        self.assertIn("键盘", s)
        self.assertNotIn("x=", s)


class TestFallbackAction(unittest.TestCase):
    def _payload(self, *, present=True, status="upright", items=()):
        return {
            "detections": list(items),
            "pose": ({"present": True, "status": status} if present else None),
        }

    def test_hunch_turns_alert(self):
        a = fallback_action(self._payload(status="hunch"))
        self.assertEqual(a["tool"], "light.preset")
        self.assertEqual(a["args"]["name"], "alert")

    def test_focus_item_points_with_coords(self):
        a = fallback_action(self._payload(
            items=[{"name": "书", "x": 12.0, "y": 4.0}]))
        self.assertEqual(a["tool"], "arm.point_at")
        self.assertEqual(a["args"]["target"], "书")
        self.assertAlmostEqual(a["args"]["x"], 12.0)

    def test_nobody_goes_night(self):
        self.assertEqual(
            fallback_action(self._payload(present=False))["args"]["name"], "night")

    def test_no_focus_item_keeps_neutral(self):
        a = fallback_action(self._payload(
            items=[{"name": "杯子", "x": 1.0, "y": 2.0}]))
        self.assertEqual(a["args"]["name"], "neutral")


class TestStateFile(unittest.TestCase):
    # 不建临时目录：受限环境（Windows 沙箱）里进程创建的空目录之后可能删不掉。
    # 文件直接写在当前工作目录，测试结束删文件；建目录的用例落在 runs/（已 gitignore）。
    def setUp(self):
        self._uid = f"{os.getpid()}_{uuid.uuid4().hex[:8]}"

    def test_creates_parent_dirs_and_valid_json(self):
        nested = Path("runs") / f"state_test_{self._uid}" / "state.json"
        try:
            statefile.write_state(nested, {"t": 1.5, "objects": []})
            self.assertTrue(nested.exists())
            self.assertEqual(json.loads(nested.read_text(encoding="utf-8")),
                             {"t": 1.5, "objects": []})
        finally:
            shutil.rmtree(nested.parent, ignore_errors=True)

    def test_overwrites_and_leaves_no_tmp(self):
        p = Path(f"state_test_{self._uid}.json")
        try:
            statefile.write_state(p, {"n": 1})
            statefile.write_state(p, {"n": 2})
            self.assertEqual(json.loads(p.read_text(encoding="utf-8")), {"n": 2})
            leftovers = [n.name for n in Path(".").glob(f"state_test_{self._uid}*")
                         if n.name != p.name]
            self.assertEqual(leftovers, [])
        finally:
            p.unlink(missing_ok=True)

    def test_chinese_kept_readable_and_indent(self):
        p = Path(f"state_test_{self._uid}.json")
        try:
            statefile.write_state(p, {"cls": "台灯"}, indent=2)
            raw = p.read_text(encoding="utf-8")
            self.assertIn("台灯", raw)          # ensure_ascii=False
            self.assertIn("\n  ", raw)          # indent=2
            self.assertTrue(raw.endswith("\n"))
        finally:
            p.unlink(missing_ok=True)


def _intr(fx=600.0, fy=600.0, cx=320.0, cy=240.0) -> Intrinsics:
    return Intrinsics(fx=fx, fy=fy, cx=cx, cy=cy, width=640, height=480)


@unittest.skipIf(np is None, "CI 不装 numpy")
class TestDepthMath(unittest.TestCase):
    def test_sample_ignores_zero_and_far(self):
        z = np.zeros((40, 40), dtype=np.uint16)
        z[8:32, 8:32] = 800
        z[12, 12] = 0            # 空洞
        z[13, 13] = 20000        # 超量程
        self.assertEqual(sample_depth(z, (6, 6, 34, 34)), 800.0)

    def test_sample_none_when_no_valid_pixel(self):
        self.assertIsNone(sample_depth(np.zeros((20, 20), np.uint16),
                                       (0, 0, 20, 20)))
        self.assertIsNone(sample_depth(None, (0, 0, 1, 1)))
        self.assertIsNone(sample_depth(np.zeros((20, 20), np.uint16), None))

    def test_deproject_known_point(self):
        self.assertEqual(camera_point(320, 240, 1000, _intr()),
                         (0.0, 0.0, 1000.0))
        x, y, z = camera_point(620, 240, 1000, _intr())
        self.assertAlmostEqual(x, 500.0)
        self.assertAlmostEqual(y, 0.0)
        self.assertAlmostEqual(z, 1000.0)

    def test_desk_point_level_camera(self):
        x, y, h = desk_point(320, 240, 1000, _intr(),
                             mount_height_cm=55.0, tilt_deg=0.0)
        self.assertAlmostEqual(x, 100.0)       # 正前方 1m
        self.assertAlmostEqual(y, 0.0)
        self.assertAlmostEqual(h, 55.0)        # 与光心等高

    def test_desk_point_below_center_is_lower(self):
        # 画面下沿：相机下方 400mm → 桌面高度 55-40=15cm
        x, y, h = desk_point(320, 480, 1000, _intr(),
                             mount_height_cm=55.0, tilt_deg=0.0)
        self.assertAlmostEqual(h, 15.0)
        self.assertAlmostEqual(x, 100.0)


@unittest.skipIf(np is None, "CI 不装 numpy")
class TestDeskCalibration(unittest.TestCase):
    PX = [(0, 0), (200, 0), (0, 200), (200, 200)]
    CM = [(0, 0), (20, 0), (0, 20), (20, 20)]

    def test_maps_quad_to_desk(self):
        cal = DeskCalibration.from_points(self.PX, self.CM)
        self.assertEqual(cal.to_desk(100, 100), (10.0, 10.0))
        self.assertEqual(cal.to_desk(0, 200), (0.0, 20.0))
        self.assertEqual(cal.to_desk(200, 0), (20.0, 0.0))

    def test_save_load_roundtrip(self):
        d = Path("runs") / f"calib_{uuid.uuid4().hex[:8]}"
        try:
            p = DeskCalibration.from_points(self.PX, self.CM).save(d / "calib.json")
            cal = DeskCalibration.load(p)
            self.assertEqual(cal.to_desk(100, 100), (10.0, 10.0))
            self.assertIsNotNone(json.loads(p.read_text(encoding="utf-8"))["homography"])
        finally:
            shutil.rmtree(d, ignore_errors=True)

    def test_requires_four_points(self):
        with self.assertRaises(ValueError):
            DeskCalibration.from_points(self.PX[:3], self.CM[:3])
        with self.assertRaises(ValueError):
            DeskCalibration.from_points(self.PX, self.CM[:3])


@unittest.skipIf(np is None, "CI 不装 numpy")
class TestEngineDepth(unittest.TestCase):
    class _Frame:
        shape = (480, 640, 3)

    class _Detector:
        def detect(self, frame):
            return [Detection("杯子", 0.9, box=(100, 100, 200, 200),
                              x=21.4, y=7.8)]

        def close(self):
            pass

    class _Pose:
        def estimate(self, frame):
            return {"angle": 8.0, "landmarks": [[100, 100, 0.9]] * 17,
                    "box": [0, 0, 10, 10], "conf": 0.9, "keypoints": None}

        def close(self):
            pass

    def _engine(self, vision: dict | None = None):
        from lamp_host.vision.engine import VisionEngine
        cfg = {"vision": vision or {"depth": {"mount_height_cm": 55,
                                              "tilt_deg": 0}}}
        return VisionEngine(cfg, detector=self._Detector(), pose=self._Pose())

    def _depth(self, mm=1000):
        return DepthFrame(np.full((480, 640), mm, dtype=np.uint16), _intr())

    def test_depth_fills_height_and_distance(self):
        p = self._engine().process(self._Frame(), now=0.0, depth=self._depth())
        self.assertTrue(p["depth"]["available"])
        d = p["detections"][0]
        self.assertEqual(d["depth_mm"], 1000.0)
        self.assertAlmostEqual(d["z"], 70.0)     # 光心下方 150mm → 55+15
        # 没标定时 x/y 仍是 pixel_to_desk 的近似值，只有 z 用深度
        self.assertEqual(d["x"], 21.4)
        self.assertEqual(d["y"], 7.8)

    def test_pose_gets_depth(self):
        p = self._engine().process(self._Frame(), now=0.0, depth=self._depth())
        self.assertEqual(p["pose"]["depth_mm"], 1000.0)
        self.assertAlmostEqual(p["pose"]["height_cm"], 78.3, places=1)

    def test_calibration_overrides_xy(self):
        d = Path("runs") / f"calib_{uuid.uuid4().hex[:8]}"
        try:
            calib_path = DeskCalibration.from_points(
                TestDeskCalibration.PX, TestDeskCalibration.CM
            ).save(d / "calib.json")
            eng = self._engine({"depth": {"mount_height_cm": 55, "tilt_deg": 0},
                                "desk": {"calib": str(calib_path)}})
            p = eng.process(self._Frame(), now=0.0, depth=self._depth())
            det = p["detections"][0]
            self.assertAlmostEqual(det["x"], 15.0)   # 像素 (150,150) → 15cm
            self.assertAlmostEqual(det["y"], 15.0)
        finally:
            shutil.rmtree(d, ignore_errors=True)

    def test_without_depth_unchanged(self):
        p = self._engine().process(self._Frame(), now=0.0)
        self.assertEqual(p["depth"], {"available": False})
        self.assertNotIn("depth_mm", p["detections"][0])
        self.assertEqual(p["detections"][0]["z"], 0.0)


if __name__ == "__main__":
    unittest.main()
