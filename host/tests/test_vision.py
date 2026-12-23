"""S02 骨架的单元测试：驼背判定的时间语义是重点。

这些规则一旦定错，演示时要么一直不提醒、要么一直提醒，非常显眼。
"""
from __future__ import annotations

import json
import math
import os
import shutil
import unittest
import uuid
from pathlib import Path

from lamp_host.vision import measurement_fields, statefile
from lamp_host.vision.scene import describe_scene, fallback_action
from lamp_host.vision.base import (Detection, HunchMonitor, NullDetector,
                                   detections_to_ctx, pixel_to_desk)

try:                                    # CI 不装 numpy，深度用例整体跳过
    import numpy as np
    from lamp_host.vision.depth import (Calib, DepthFrame, Intrinsics,
                                        camera_point, color_box_to_depth_box,
                                        color_to_depth_point, sample_depth)
except ModuleNotFoundError:             # pragma: no cover
    np = None
    Calib = DepthFrame = Intrinsics = camera_point = sample_depth = None
    color_to_depth_point = color_box_to_depth_box = None
from lamp_host.vision.paper import (PAPER_CORNERS_CM, PaperCalibration,
                                    paper_report)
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


def _scale_T(s=0.1, t=(0.0, 0.0, 0.0)):
    """相机 mm → 桌面 cm 的最简外参：等比缩放 + 平移。"""
    return np.array([[s, 0, 0, t[0]], [0, s, 0, t[1]],
                     [0, 0, s, t[2]], [0, 0, 0, 1.0]])


@unittest.skipIf(np is None, "CI 不装 numpy")
class TestDepthSampling(unittest.TestCase):
    def test_returns_median_and_count(self):
        z = np.zeros((40, 40), dtype=np.uint16)
        z[8:32, 8:32] = 800
        z[12, 12] = 0                       # 空洞
        z[13, 13] = 20000                   # 超量程
        med, n = sample_depth(z, (6, 6, 34, 34))
        self.assertEqual(med, 800.0)
        self.assertGreater(n, 0)
        self.assertLess(n, 24 * 24)         # 0 和超量程都被剔掉

    def test_none_when_no_valid_pixel(self):
        self.assertEqual(sample_depth(np.zeros((20, 20), np.uint16),
                                      (0, 0, 20, 20)), (None, 0))
        self.assertEqual(sample_depth(None, (0, 0, 1, 1)), (None, 0))
        self.assertEqual(sample_depth(np.zeros((20, 20), np.uint16),
                                      None), (None, 0))

    def test_camera_point_known(self):
        self.assertEqual(camera_point(320, 240, 1000, _intr()),
                         (0.0, 0.0, 1000.0))
        x, y, _ = camera_point(620, 240, 1000, _intr())
        self.assertAlmostEqual(x, 500.0)
        self.assertAlmostEqual(y, 0.0)


@unittest.skipIf(np is None, "CI 不装 numpy")
class TestCalib(unittest.TestCase):
    def _calib(self) -> Calib:
        return Calib(_scale_T(), desk_height_cm=12.0)

    def test_to_desk_subtracts_height(self):
        self.assertEqual(self._calib().to_desk(320, 240, 1000, _intr()),
                         (0.0, 0.0, 88.0))          # 100cm - h

    def test_from_points_recovers_transform(self):
        # pd 是 T 输出（含 z_world=100），to_desk 再减 h=12 → 88
        pd = [(0.0, 0.0, 100.0), (20.0, 0.0, 100.0),
              (0.0, 10.0, 100.0), (20.0, 10.0, 100.0)]
        pc = [(x / 0.1, y / 0.1, 1000.0) for x, y, _ in pd]
        cal = Calib.from_points(pc, pd, desk_height_cm=12.0)
        self.assertLess(cal.residual_mm["mean"], 1.0)
        self.assertEqual(cal.to_desk(320, 240, 1000, _intr()), (0.0, 0.0, 88.0))

    def test_from_points_rejects_bad_residual(self):
        pd = [(0.0, 0.0, 100.0), (20.0, 0.0, 100.0),
              (0.0, 10.0, 100.0), (20.0, 10.0, 156.0)]   # 第 4 点偏 56mm
        pc = [(x / 0.1, y / 0.1, 1000.0) for x, y, _ in pd]
        with self.assertRaises(ValueError):
            Calib.from_points(pc, pd, desk_height_cm=12.0)

    def test_requires_four_points(self):
        with self.assertRaises(ValueError):
            Calib.from_points([(0, 0, 1000)] * 3, [(0, 0, 100)] * 3)

    def test_measure_box_valid(self):
        z = np.zeros((480, 640), dtype=np.uint16)
        z[100:200, 100:200] = 1000
        out = self._calib().measure_box(z, (100, 100, 200, 200), intr=_intr())
        self.assertTrue(out["valid"])
        self.assertIsNone(out["reason"])
        self.assertGreaterEqual(out["n_points"], 30)
        self.assertEqual(out["z"], 88.0)            # 1000mm*0.1 - 12
        self.assertLess(out["x"], 0.0)              # 中心在 cx=320 左侧

    def test_measure_box_sparse(self):
        z = np.full((480, 640), 1000, dtype=np.uint16)
        out = self._calib().measure_box(z, (10, 10, 18, 18), intr=_intr())
        self.assertFalse(out["valid"])
        self.assertEqual(out["reason"], "sparse")
        self.assertIsNone(out["x"])
        self.assertIsNone(out["z"])

    def test_measure_box_no_depth(self):
        out = self._calib().measure_box(np.zeros((480, 640), np.uint16),
                                        (100, 100, 200, 200), intr=_intr())
        self.assertEqual(out["reason"], "no_depth")
        self.assertEqual(out["n_points"], 0)

    def test_save_load_roundtrip(self):
        d = Path("runs") / f"calib_{uuid.uuid4().hex[:8]}"
        try:
            p = self._calib().save(d / "latest_T.json")
            cal = Calib.load(p)
            self.assertEqual(cal.to_desk(320, 240, 1000, _intr()), (0.0, 0.0, 88.0))
            self.assertIn("T", json.loads(p.read_text(encoding="utf-8")))
        finally:
            shutil.rmtree(d, ignore_errors=True)


class TestMeasurementFields(unittest.TestCase):
    """纯 Python：CI 不装 numpy 也必须跑到这几条（评审要求）。"""

    def test_valid_rounds_and_tags(self):
        f = measurement_fields(1.24, -2.0, 3.35, n_points=42)
        self.assertEqual((f["x"], f["y"], f["z"]), (1.2, -2.0, 3.4))
        self.assertTrue(f["valid"])
        self.assertIsNone(f["reason"])
        self.assertEqual((f["frame"], f["unit"], f["mode"]),
                         ("desk", "cm", "approx"))

    def test_invalid_nulls_and_keeps_reason(self):
        f = measurement_fields(None, 1.0, None, n_points=3, reason="sparse")
        self.assertFalse(f["valid"])
        self.assertIsNone(f["x"])
        self.assertIsNone(f["z"])
        self.assertEqual(f["reason"], "sparse")

    def test_default_reason_is_no_depth(self):
        self.assertEqual(measurement_fields()["reason"], "no_depth")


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

    def _engine(self, calib=None):
        from lamp_host.vision.engine import VisionEngine
        eng = VisionEngine({}, detector=self._Detector(), pose=self._Pose())
        if calib is not None:
            eng._calib = calib
            eng._calib_loaded = True
        return eng

    def _depth(self, mm=1000):
        return DepthFrame(np.full((480, 640), mm, dtype=np.uint16), _intr())

    def test_calibrated_gives_valid_desk_coords(self):
        p = self._engine(Calib(_scale_T(), 12.0)).process(
            self._Frame(), now=0.0, depth=self._depth())
        self.assertEqual(p["depth"], {"available": True, "mode": "depth"})
        d = p["detections"][0]
        self.assertTrue(d["valid"])
        self.assertEqual(d["mode"], "depth")
        self.assertEqual((d["frame"], d["unit"]), ("desk", "cm"))
        self.assertAlmostEqual(d["z"], 88.0)
        self.assertGreaterEqual(d["n_points"], 30)

    def test_pose_gets_desk_point(self):
        p = self._engine(Calib(_scale_T(), 12.0)).process(
            self._Frame(), now=0.0, depth=self._depth())
        self.assertEqual(p["pose"]["depth_mm"], 1000.0)
        self.assertEqual(p["pose"]["desk"]["frame"], "desk")
        self.assertAlmostEqual(p["pose"]["desk"]["z"], 88.0, places=1)

    def test_depth_without_calib_is_null(self):
        p = self._engine().process(self._Frame(), now=0.0, depth=self._depth())
        d = p["detections"][0]
        self.assertFalse(d["valid"])
        self.assertIsNone(d["x"])
        self.assertIsNone(d["y"])
        self.assertIsNone(d["z"])
        self.assertEqual(d["reason"], "no_calib")
        self.assertGreater(d["n_points"], 0)

    def test_approx_without_depth(self):
        p = self._engine().process(self._Frame(), now=0.0)
        d = p["detections"][0]
        self.assertEqual(p["depth"], {"available": False, "mode": "approx"})
        self.assertEqual(d["mode"], "approx")
        self.assertTrue(d["valid"])
        self.assertEqual((d["x"], d["y"], d["z"]), (21.4, 7.8, 0.0))
        self.assertEqual(d["n_points"], 0)

    def test_depth_box_is_aligned_from_color_box(self):
        # 深度只在"彩色框按视场角映射后"的位置有效；若引擎拿彩色框原样采样会 no_depth
        from lamp_host.vision.depth import color_box_to_depth_box
        db = color_box_to_depth_box((100, 100, 200, 200), 640, 480, _intr(),
                                    hfov_deg=80.9, vfov_deg=51.7)
        z = np.zeros((480, 640), dtype=np.uint16)
        z[max(0, db[1]):db[3], max(0, db[0]):db[2]] = 1000
        p = self._engine(Calib(_scale_T(), 12.0)).process(
            self._Frame(), now=0.0, depth=DepthFrame(z, _intr()))
        d = p["detections"][0]
        self.assertTrue(d["valid"])
        self.assertEqual(d["mode"], "depth")
        self.assertAlmostEqual(d["z"], 88.0, places=1)
        self.assertEqual(d["box"], [100, 100, 200, 200])     # 输出的仍是彩色像素框


class TestOpenNIBackend(unittest.TestCase):
    def test_missing_dll_raises_actionable_error(self):
        from lamp_host.vision.openni2 import OniCamera, find_dll
        if find_dll() is not None:
            self.skipTest("本机已装 OpenNI2，跳过缺失路径")
        with self.assertRaises(RuntimeError) as ctx:
            OniCamera().open()
        self.assertIn("OpenNI2.dll", str(ctx.exception))
        self.assertIn("OPENNI2_REDIST", str(ctx.exception))


class TestAiSnapshot(unittest.TestCase):
    def test_empty_payload(self):
        from lamp_host.vision.aiview import VERSION, to_ai_snapshot
        s = to_ai_snapshot(None)
        self.assertEqual(s["v"], VERSION)
        self.assertEqual(s["objects"], [])
        self.assertEqual(s["count"], 0)
        self.assertFalse(s["person"]["present"])
        self.assertEqual(s["frame"], {"w": None, "h": None})
        self.assertFalse(s["truncated"])

    def test_objects_center_pixel_norm_and_pos(self):
        from lamp_host.vision.aiview import to_ai_snapshot
        payload = {
            "ts": 1000.0, "frame": {"width": 640, "height": 480},
            "detections": [
                {"id": 1, "name": "手机", "conf": 0.812,
                 "box": [200, 100, 260, 200], "center": [230.0, 150.0],
                 "x": 12.3, "y": -4.5, "z": 0.0, "valid": True,
                 "mode": "approx", "reason": None},
                {"id": 2, "name": "书", "conf": 0.5,
                 "box": [0, 0, 100, 100], "center": None,
                 "x": None, "y": None, "z": None, "valid": False,
                 "mode": "depth", "reason": "no_calib"},
            ],
            "pose": None,
        }
        s = to_ai_snapshot(payload)
        self.assertEqual(s["count"], 2)
        o = s["objects"][0]
        self.assertEqual(o["name"], "手机")
        self.assertEqual(o["center_px"], [230.0, 150.0])
        self.assertAlmostEqual(o["center_norm"][0], 0.359, delta=1e-3)
        self.assertAlmostEqual(o["center_norm"][1], 0.3125, delta=1e-3)
        self.assertEqual(o["pos_cm"], [12.3, -4.5, 0.0])
        self.assertAlmostEqual(o["conf"], 0.812)
        self.assertTrue(o["valid"])
        self.assertFalse(s["truncated"])
        # center 缺省时退回框中心
        o2 = s["objects"][1]
        self.assertEqual(o2["center_px"], [50.0, 50.0])
        self.assertAlmostEqual(o2["center_norm"][0], 0.078, delta=1e-3)
        self.assertAlmostEqual(o2["center_norm"][1], 0.104, delta=1e-3)
        self.assertIsNone(o2["pos_cm"])
        self.assertFalse(o2["valid"])
        self.assertEqual(o2["reason"], "no_calib")

    def test_person_skeleton_and_posture(self):
        from lamp_host.vision.aiview import SKELETON_ORDER, to_ai_snapshot
        lms = [[0.0, 0.0, 0.0] for _ in range(17)]
        lms[5] = [320.0, 240.0, 0.9]   # left_shoulder
        lms[6] = [320.0, 240.0, 0.9]
        lms[11] = [320.0, 300.0, 0.8]
        lms[12] = [320.0, 300.0, 0.8]
        payload = {
            "ts": 1000.0, "frame": {"width": 640, "height": 480},
            "detections": [],
            "pose": {"present": True, "box": [200, 100, 440, 380],
                     "conf": 0.93, "landmarks": lms, "angle": 31.24,
                     "status": "hunch", "hunched": True, "alert": False,
                     "desk": {"x": 10.0, "y": 0.0, "z": 5.5}},
        }
        s = to_ai_snapshot(payload)
        p = s["person"]
        self.assertTrue(p["present"])
        self.assertEqual(p["posture"], "hunch")
        self.assertTrue(p["hunch"])
        self.assertFalse(p["alert"])
        self.assertEqual(p["lean_deg"], 31.2)
        self.assertEqual(p["center_px"], [320.0, 270.0])   # 肩+髋中点
        self.assertAlmostEqual(p["center_norm"][0], 0.5, delta=1e-3)
        self.assertAlmostEqual(p["center_norm"][1], 0.5625, delta=1e-3)
        self.assertEqual(p["pos_cm"], [10.0, 0.0, 5.5])
        self.assertEqual(len(p["skeleton"]), 17)
        self.assertEqual(p["skeleton"][5], [0.5, 0.5, 0.9])
        self.assertEqual(s["skeleton_order"], list(SKELETON_ORDER))

    def test_truncates_objects_and_serializes_utf8(self):
        import json
        from lamp_host.vision.aiview import to_ai_snapshot
        payload = {"frame": {"width": 640, "height": 480},
                   "detections": [{"name": f"物品{i}", "box": [0, 0, 10, 10]}
                                  for i in range(5)], "pose": None}
        s = to_ai_snapshot(payload, max_objects=2)
        self.assertEqual(s["count"], 5)
        self.assertTrue(s["truncated"])
        self.assertEqual(len(s["objects"]), 2)
        text = json.dumps(s, ensure_ascii=False)
        self.assertIn("物品0", text)
        self.assertIn('"v": "scene_v1"', text)


    def test_legacy_payload_without_valid_key_is_approx_valid(self):
        from lamp_host.vision.aiview import to_ai_snapshot
        payload = {"frame": {"width": 640, "height": 480},
                   "detections": [{"name": "瓶子", "conf": 0.8,
                                   "box": [297, 121, 332, 206],
                                   "x": 31.4, "y": 0.3, "z": 0.0}],
                   "pose": None}
        o = to_ai_snapshot(payload)["objects"][0]
        self.assertEqual(o["pos_cm"], [31.4, 0.3, 0.0])
        self.assertTrue(o["valid"])
        self.assertEqual(o["mode"], "approx")
        self.assertIsNone(o["reason"])


class TestPaperFrame(unittest.TestCase):
    """A4 纸面坐标：原点纸中心，x=长边 P0→P1，y=短边 P0→P3，单位 cm。"""

    RECT = [(100.0, 50.0), (700.0, 50.0), (700.0, 470.0), (100.0, 470.0)]
    PERSP = [(150.0, 80.0), (520.0, 120.0), (600.0, 430.0), (120.0, 400.0)]

    def test_corners_center_and_axes(self):
        c = PaperCalibration(self.RECT)
        for (u, v), (x, y) in zip(self.RECT, PAPER_CORNERS_CM):
            px, py = c.to_paper(u, v)
            self.assertAlmostEqual(px, x, places=6)
            self.assertAlmostEqual(py, y, places=6)
        self.assertAlmostEqual(c.to_paper(400.0, 260.0)[0], 0.0, places=6)
        self.assertAlmostEqual(c.to_paper(400.0, 260.0)[1], 0.0, places=6)
        # 长边中点 y 应为 -短边/2；向 P1 方向是 +x
        mx, my = c.to_paper(400.0, 50.0)
        self.assertAlmostEqual(mx, 0.0, places=6)
        self.assertAlmostEqual(my, -10.5, places=6)
        qx, qy = c.to_paper(550.0, 260.0)
        self.assertGreater(qx, 0.0)
        self.assertAlmostEqual(qy, 0.0, places=6)
        # 向 P3 方向是 +y
        _, sy = c.to_paper(400.0, 365.0)
        self.assertGreater(sy, 0.0)

    def test_perspective_roundtrip(self):
        c = PaperCalibration(self.PERSP)
        for u, v in [(150.0, 80.0), (400.0, 260.0), (280.0, 150.0), (560.0, 380.0)]:
            x, y = c.to_paper(u, v)
            u2, v2 = c.to_pixel(x, y)
            self.assertAlmostEqual(u2, u, places=4)
            self.assertAlmostEqual(v2, v, places=4)
        x, y = c.to_paper(*c.to_pixel(0.0, 0.0))
        self.assertAlmostEqual(x, 0.0, places=6)
        self.assertAlmostEqual(y, 0.0, places=6)
        self.assertTrue(c.contains(0.0, 0.0))
        self.assertFalse(c.contains(15.0, 0.0))
        self.assertFalse(c.contains(0.0, -10.6))

    def test_bad_corners_rejected(self):
        with self.assertRaises(ValueError):
            PaperCalibration([(0, 0), (100, 100), (100, 0), (0, 100)])  # 交叉
        with self.assertRaises(ValueError):
            PaperCalibration([(0, 0), (10, 10), (20, 20), (30, 30)])    # 共线

    def test_save_load_roundtrip(self):
        d = Path("runs")
        d.mkdir(exist_ok=True)
        p = d / f"paper_test_{uuid.uuid4().hex}.json"
        c = PaperCalibration(self.PERSP)
        try:
            c.save(p)
            c2 = PaperCalibration.load(p)
            self.assertEqual(c2.corners_px, c.corners_px)
            self.assertEqual(c2.to_dict()["size_cm"], [29.7, 21.0])
            u, v = c2.to_pixel(3.0, -2.0)
            x, y = c2.to_paper(u, v)
            self.assertAlmostEqual(x, 3.0, places=4)
            self.assertAlmostEqual(y, -2.0, places=4)
        finally:
            p.unlink(missing_ok=True)

    def test_paper_report_phone(self):
        c = PaperCalibration(self.RECT)
        # 框中心在纸中心：手机正中
        items = [{"name": "手机", "conf": 0.9, "box": [360, 230, 440, 290]}]
        r = paper_report(items, c, target="手机", frame_size=(640, 480), ts=1.0)
        self.assertEqual(r["source"], "vision/paper")
        self.assertTrue(r["phone"]["present"])
        self.assertAlmostEqual(r["phone"]["x"], 0.0, places=1)
        self.assertAlmostEqual(r["phone"]["y"], 0.0, places=1)
        self.assertTrue(r["phone"]["in_paper"])
        self.assertEqual(r["paper"]["size_cm"], [29.7, 21.0])
        # 多个手机：取置信度最高的；纸外的标记 in_paper=False
        items = [
            {"name": "手机", "conf": 0.4, "box": [360, 230, 440, 290]},
            {"name": "手机", "conf": 0.8, "box": [700, 50, 760, 90]},
            {"name": "杯子", "conf": 0.6, "box": [360, 230, 440, 290]},
        ]
        r = paper_report(items, c, target="手机", ts=2.0)
        self.assertAlmostEqual(r["phone"]["conf"], 0.8, places=3)
        self.assertFalse(r["phone"]["in_paper"])
        self.assertEqual(len(r["detections"]), 3)
        # 目标不在画面里
        r = paper_report([], c, target="手机", ts=3.0)
        self.assertFalse(r["phone"]["present"])


class TestPaperDetectOrder(unittest.TestCase):
    """paper_detect 的纯 Python 部分（CI 没有 cv2/numpy 也能跑）。"""

    def test_order_paper_corners_landscape(self):
        from lamp_host.vision.paper_detect import order_paper_corners
        pts = [(300, 200), (300, 100), (150, 100), (150, 200)]
        p = order_paper_corners(pts)
        self.assertEqual(p[0], (150.0, 100.0))   # P0 = 左上
        self.assertEqual(p[1], (300.0, 100.0))   # P0→P1 = 长边（x+，朝右）
        self.assertEqual(p[2], (300.0, 200.0))
        self.assertEqual(p[3], (150.0, 200.0))

    def test_order_paper_corners_vertical_long_edge_points_up(self):
        from lamp_host.vision.paper_detect import order_paper_corners
        pts = [(200, 250), (100, 250), (100, 100), (200, 100)]
        p = order_paper_corners(pts)
        du, dv = p[1][0] - p[0][0], p[1][1] - p[0][1]
        self.assertAlmostEqual(du, 0.0, places=6)
        self.assertLess(dv, 0.0)                 # 长边朝画面上方
        # P0→P3 是短边，与长边垂直
        dot = (p[1][0] - p[0][0]) * (p[3][0] - p[0][0]) + (p[1][1] - p[0][1]) * (p[3][1] - p[0][1])
        self.assertAlmostEqual(dot, 0.0, places=6)

    def test_order_paper_corners_requires_four_points(self):
        from lamp_host.vision.paper_detect import order_paper_corners
        with self.assertRaises(ValueError):
            order_paper_corners([(0, 0), (1, 1), (2, 2)])

    def test_median_corners_aligned_and_jitter_reduced(self):
        from lamp_host.vision.paper_detect import median_corners
        a = [(0.0, 0.0), (300.0, 0.0), (300.0, 210.0), (0.0, 210.0)]
        b = [(2.0, 1.0), (302.0, 1.0), (302.0, 211.0), (2.0, 211.0)]
        c = [(1.0, 0.0), (301.0, 0.0), (301.0, 210.0), (1.0, 210.0)]
        c_rot = c[1:] + c[:1]          # 循环移位的同一组点也要对齐
        out = median_corners([a, b, c_rot])
        self.assertEqual(out, [(1.0, 0.0), (301.0, 0.0), (301.0, 210.0), (1.0, 210.0)])
        self.assertIsNone(median_corners([]))
        self.assertIsNone(median_corners(None))

    def test_detect_a4_import_without_numpy(self):
        # 模块本身不导入 cv2/numpy；缺依赖时 detect_a4 才报错
        import lamp_host.vision.paper_detect as pd
        self.assertEqual(pd.A4_LONG_CM, 29.7)
        self.assertEqual(pd.A4_SHORT_CM, 21.0)


@unittest.skipIf(np is None, "CI 不装 numpy")
class TestColorDepthAlign(unittest.TestCase):
    """彩色(80.9°×51.7°) → 深度(58.6°×45.9°) 的视场角近似映射。"""

    def _depth_intr(self):
        return Intrinsics(570.34, 570.34, 320.0, 240.0, 640, 480)

    def test_center_maps_to_depth_principal_point(self):
        u, v = color_to_depth_point(320.0, 240.0, 640, 480, self._depth_intr())
        self.assertAlmostEqual(u, 320.0, places=3)
        self.assertAlmostEqual(v, 240.0, places=3)

    def test_wide_color_corner_falls_outside_depth_frame(self):
        # 彩色视场角比深度大：彩色四角映射后落在深度画面之外（没做 D2C 的代价）
        u, v = color_to_depth_point(0.0, 0.0, 640, 480, self._depth_intr())
        self.assertLess(u, 0.0)
        self.assertLess(v, 0.0)
        u2, v2 = color_to_depth_point(640.0, 480.0, 640, 480, self._depth_intr())
        self.assertGreater(u2, 640.0)
        self.assertGreater(v2, 480.0)

    def test_identity_when_fov_matches_depth(self):
        intr = self._depth_intr()
        hfov = 2.0 * math.degrees(math.atan(intr.cx / intr.fx))
        vfov = 2.0 * math.degrees(math.atan(intr.cy / intr.fy))
        for u, v in ((100.0, 80.0), (320.0, 240.0), (500.0, 400.0)):
            u2, v2 = color_to_depth_point(u, v, 640, 480, intr,
                                          hfov_deg=hfov, vfov_deg=vfov)
            self.assertAlmostEqual(u2, u, places=6)
            self.assertAlmostEqual(v2, v, places=6)

    def test_box_maps_inside_and_returns_ints(self):
        b = color_box_to_depth_box((160, 120, 480, 360), 640, 480, self._depth_intr())
        self.assertIsInstance(b[0], int)
        self.assertLessEqual(b[0], b[2])
        self.assertLessEqual(b[1], b[3])
        self.assertLess(b[0], 160)       # 彩色框在更广的视场里 → 映射后更靠内
        self.assertGreater(b[2], 480)


@unittest.skipIf(np is None, "CI 不装 numpy")
class TestCalibrateFromPaper(unittest.TestCase):
    """A4 纸辅助标定：合成深度平面 z=1000mm，彩色/深度同视场（像素 1:1）。"""

    def _frame(self, z_mm=1000):
        return DepthFrame(np.full((480, 640), z_mm, dtype=np.uint16), _intr())

    def _fov(self):
        intr = _intr()
        return (2.0 * math.degrees(math.atan(intr.cx / intr.fx)),
                2.0 * math.degrees(math.atan(intr.cy / intr.fy)))

    def _corners(self):
        # 距 1m、fx=600 时，A4 半宽 14.85cm/0.1→148.5mm→89.1px，半高 10.5cm→63px
        return [(320.0 - 89.1, 240.0 - 63.0), (320.0 + 89.1, 240.0 - 63.0),
                (320.0 + 89.1, 240.0 + 63.0), (320.0 - 89.1, 240.0 + 63.0)]

    def test_paper_corners_in_desk_axis_and_yaw(self):
        from lamp_host.vision.calibrate import paper_corners_in_desk
        pts = paper_corners_in_desk((0.0, 0.0), 0.0)
        self.assertEqual([(round(x, 2), round(y, 2), round(z, 2)) for x, y, z in pts],
                         [(-14.85, -10.5, 12.0), (14.85, -10.5, 12.0),
                          (14.85, 10.5, 12.0), (-14.85, 10.5, 12.0)])
        rot = paper_corners_in_desk((10.0, -5.0), 90.0)
        self.assertAlmostEqual(rot[1][0], 10.0 + 10.5, places=6)   # y=-10.5 → +10.5
        self.assertAlmostEqual(rot[1][1], -5.0 + 14.85, places=6)  # x=14.85 → +14.85

    def test_fit_plane_rejects_outlier(self):
        from lamp_host.vision.calibrate import fit_plane
        pts = [(float(i * 5), float(j * 5), 1000.0)
               for i in range(20) for j in range(20)]
        pts.append((0.0, 0.0, 1300.0))          # 离群点
        n, d, keep, rms = fit_plane(pts, tol_mm=15.0)
        self.assertEqual(int(keep.sum()), 400)
        self.assertEqual(len(pts), 401)
        self.assertAlmostEqual(abs(n[2]), 1.0, places=6)
        self.assertAlmostEqual(rms, 0.0, places=6)
        self.assertAlmostEqual(d, -1000.0 * n[2], places=3)

    def test_calibrate_from_paper_recovers_desk_points(self):
        from lamp_host.vision.calibrate import calibrate_from_paper
        hfov, vfov = self._fov()
        calib, info = calibrate_from_paper(
            self._corners(), (640, 480), self._frame(),
            hfov_deg=hfov, vfov_deg=vfov)
        self.assertLess(calib.residual_mm["mean"], 10.0)
        self.assertLess(calib.residual_mm["max"], 15.0)
        # 相机在纸上方、+z 向上 → 纸面 y 相对 P0→P3（朝相机）自动翻转
        self.assertTrue(info["paper_axis_flipped"])
        for i, (u, v) in enumerate(self._corners()):
            ex, ey = PAPER_CORNERS_CM[i]
            out = calib.to_desk(u, v, 1000, _intr())
            self.assertAlmostEqual(out[0], ex, delta=0.1)
            self.assertAlmostEqual(out[1], -ey, delta=0.1)   # y 翻转保 z 向上
            self.assertAlmostEqual(out[2], 0.0, delta=0.1)   # 桌面系 z=0
        # 桌上方的点（更靠近相机，depth 900mm）应得到正 z（向上）
        up = calib.to_desk(320.0, 240.0, 900, _intr())
        self.assertAlmostEqual(up[2], 10.0, delta=0.2)
        self.assertEqual(info["corners_color_px"][0], [230.9, 177.0])
        self.assertAlmostEqual(info["plane_rms_mm"], 0.0, places=3)
        self.assertGreater(info["valid_points"], 1000)
        self.assertEqual(info["inlier_points"], info["valid_points"])

    def test_calibrate_with_offset_and_yaw(self):
        from lamp_host.vision.calibrate import calibrate_from_paper
        hfov, vfov = self._fov()
        calib, info = calibrate_from_paper(
            self._corners(), (640, 480), self._frame(),
            origin_xy=(10.0, 5.0), yaw_deg=90.0, hfov_deg=hfov, vfov_deg=vfov)
        self.assertEqual(info["paper_origin_cm"], [10.0, 5.0])
        self.assertEqual(info["paper_yaw_deg"], 90.0)
        self.assertTrue(info["paper_axis_flipped"])
        # P1 局部 (x=+14.85, y=+10.5)（y 翻转后）绕 +z 转 90°：→ (10-10.5, 5+14.85)
        out = calib.to_desk(320.0 + 89.1, 240.0 - 63.0, 1000, _intr())
        self.assertAlmostEqual(out[0], -0.5, delta=0.1)
        self.assertAlmostEqual(out[1], 19.85, delta=0.1)
        self.assertAlmostEqual(out[2], 0.0, delta=0.1)

    def test_paper_corners_in_desk_flip_y(self):
        from lamp_host.vision.calibrate import paper_corners_in_desk
        pts = paper_corners_in_desk((0.0, 0.0), 0.0, flip_y=True)
        self.assertEqual([(round(x, 2), round(y, 2), round(z, 2)) for x, y, z in pts],
                         [(-14.85, 10.5, 12.0), (14.85, 10.5, 12.0),
                          (14.85, -10.5, 12.0), (-14.85, -10.5, 12.0)])

    def test_calibrate_rejects_no_valid_depth(self):
        from lamp_host.vision.calibrate import calibrate_from_paper
        hfov, vfov = self._fov()
        with self.assertRaises(ValueError):
            calibrate_from_paper(self._corners(), (640, 480), self._frame(0),
                                 hfov_deg=hfov, vfov_deg=vfov)

class TestFitColorIntrinsics(unittest.TestCase):
    """彩色没有 D2C：A4 自标定彩色内参（fx=fy 方形像素 + 主点 cx/cy，Astra Pro 实测主点右偏）。"""

    def _scene(self, f_c=500.0, cx_c=365.0, cy_c=230.0):
        """合成：纸面倾斜放在 1m 处；深度相机看斜平面；彩色为针孔 (f_c, cx_c, cy_c)。"""
        intr = _intr()
        th_x, th_y = math.radians(8.0), math.radians(6.0)
        cx_, sx_ = math.cos(th_x), math.sin(th_x)
        cy_, sy_ = math.cos(th_y), math.sin(th_y)
        Rx = np.array([[1, 0, 0], [0, cx_, -sx_], [0, sx_, cx_]])
        Ry = np.array([[cy_, 0, sy_], [0, 1, 0], [-sy_, 0, cy_]])
        R = Rx @ Ry
        T = np.array([0.0, 0.0, 1000.0])
        q = np.array([(-148.5, -105.0, 0.0), (148.5, -105.0, 0.0),
                      (148.5, 105.0, 0.0), (-148.5, 105.0, 0.0)])
        P = (R @ q.T).T + T
        n = R[:, 2]
        d = -float(n @ T)
        vs, us = np.mgrid[0:480, 0:640]
        dirs = np.stack([(us - intr.cx) / intr.fx, (vs - intr.cy) / intr.fy,
                         np.ones_like(us, dtype=np.float64)], axis=-1)
        denom = dirs @ n
        lam = np.where(np.abs(denom) > 1e-9, -d / denom, 0.0)
        depth = np.clip(np.where(lam > 0, lam, 0), 0, 65535).astype(np.uint16)
        frame = DepthFrame(depth, intr)
        color = [(cx_c + f_c * X / Z, cy_c + f_c * Y / Z) for X, Y, Z in P]
        return frame, color

    def test_fit_recovers_square_pinhole_and_orders_corners(self):
        from lamp_host.vision.calibrate import fit_color_intrinsics
        frame, color = self._scene()
        scrambled = [color[2], color[3], color[0], color[1]]   # 循环移位（仍是绕纸一圈）
        out = fit_color_intrinsics(scrambled, (640, 480), frame)
        self.assertAlmostEqual(out["fx"], 500.0, delta=1.0)
        self.assertAlmostEqual(out["fy"], 500.0, delta=1.0)
        self.assertAlmostEqual(out["cx"], 365.0, delta=1.5)
        self.assertAlmostEqual(out["cy"], 230.0, delta=1.5)
        self.assertLess(out["rms_mm"], 1.0)
        cam = out["corners_cam_mm"]
        dist = [math.sqrt(sum(c * c for c in p[:3])) for p in cam]
        self.assertEqual(max(range(4), key=lambda i: dist[i]), 0)   # P0 最远
        self.assertEqual(min(range(4), key=lambda i: dist[i]), 2)   # P2 最近
        e01 = math.dist(cam[0], cam[1])
        e03 = math.dist(cam[0], cam[3])
        self.assertAlmostEqual(e01, 297.0, delta=2.0)               # P0→P1 长边
        self.assertAlmostEqual(e03, 210.0, delta=2.0)               # P0→P3 短边

    def test_calibrate_with_fit_fov_recovers_transform(self):
        from lamp_host.vision.calibrate import calibrate_from_paper
        frame, color = self._scene()
        # 不给 fit_fov：默认 80.9°/51.7° 中心近似与真实 (500,365,230) 不符 → 残差超标
        with self.assertRaises(ValueError):
            calibrate_from_paper(color, (640, 480), frame)
        calib, info = calibrate_from_paper(color, (640, 480), frame, fit_fov=True)
        self.assertLess(calib.residual_mm["mean"], 10.0)
        self.assertLess(calib.residual_mm["max"], 15.0)
        ci = info["color_intrinsics"]
        self.assertAlmostEqual(ci["fx"], 500.0, delta=1.0)
        self.assertAlmostEqual(ci["cx"], 365.0, delta=1.5)
        self.assertEqual(len(info["color_fov_deg"]), 2)
        # 该合成里角点顺序（P0 远、P2 近、x/y 都朝相机）已使 x×y 朝上 → 无需翻转
        self.assertFalse(info["paper_axis_flipped"])
        idx = {tuple(p): i for i, p in enumerate(info["corners_cam_mm"])}
        for cam in info["corners_cam_mm"]:
            i = idx[tuple(cam)]
            out = (calib.matrix @ np.array([cam[0], cam[1], cam[2], 1.0]))[:3]
            self.assertAlmostEqual(out[0], PAPER_CORNERS_CM[i][0], delta=0.15)
            self.assertAlmostEqual(out[1], PAPER_CORNERS_CM[i][1], delta=0.15)
            self.assertAlmostEqual(out[2], 12.0, delta=0.15)
        # 朝相机方向的点（沿纸面法向往相机移 100mm = 升高 10cm）→ 世界 z 应升到 22
        cc = np.array(info["corners_cam_mm"], dtype=np.float64)
        n = np.cross(cc[1] - cc[0], cc[3] - cc[0])
        n = n / np.linalg.norm(n)
        if float(n @ (-cc.mean(axis=0))) < 0:
            n = -n
        up = (calib.matrix @ np.array([*(cc[0] + 100.0 * n), 1.0]))[:3]
        self.assertAlmostEqual(up[2], 22.0, delta=0.3)


class TestCoordinateStabilizer(unittest.TestCase):
    """坐标时间稳定化：滑窗中位数 + 波动判定（纯 Python，CI 不依赖 numpy）。"""

    def test_median_and_stable(self):
        from lamp_host.vision.stabilize import CoordinateStabilizer
        s = CoordinateStabilizer(window_s=1.0, min_samples=3, max_std_cm=1.0)
        out = None
        for i in range(4):
            out = s.update(7, 10.0 + (i % 2) * 0.4, 5.0, 2.0, now=0.1 * i)
        self.assertEqual(out["x"], 10.2)          # 10.0/10.4/10.0/10.4 中位数
        self.assertEqual(out["n_samples"], 4)
        self.assertTrue(out["stable"])
        self.assertLessEqual(out["std_cm"], 1.0)

    def test_unstable_on_jitter(self):
        from lamp_host.vision.stabilize import CoordinateStabilizer
        s = CoordinateStabilizer(window_s=1.0, min_samples=3, max_std_cm=1.0)
        for i, x in enumerate((10.0, 14.0, 18.0, 22.0)):
            out = s.update(1, x, 0.0, 0.0, now=0.1 * i)
        self.assertFalse(out["stable"])
        self.assertGreater(out["std_cm"], 1.0)

    def test_window_prunes_old_samples(self):
        from lamp_host.vision.stabilize import CoordinateStabilizer
        s = CoordinateStabilizer(window_s=0.5, min_samples=2, max_std_cm=5.0)
        s.update(1, 1.0, 0.0, 0.0, now=0.0)
        s.update(1, 2.0, 0.0, 0.0, now=0.2)
        out = s.update(1, 9.0, 0.0, 0.0, now=1.0)  # 旧样本全部过期
        self.assertEqual(out["n_samples"], 1)
        self.assertEqual(out["x"], 9.0)
        self.assertFalse(out["stable"])

    def test_none_is_not_stable(self):
        from lamp_host.vision.stabilize import CoordinateStabilizer
        s = CoordinateStabilizer()
        self.assertEqual(s.update(1, None, 0.0, 0.0, 0.0), {"stable": False})

    def test_engine_applies_stabilizer(self):
        if np is None:
            self.skipTest("需要 numpy")
        from lamp_host.vision.engine import VisionEngine
        from lamp_host.vision.stabilize import CoordinateStabilizer

        class _Det:
            def detect(self, frame):
                return [Detection("杯子", 0.9, box=(100, 100, 200, 200), x=21.4, y=7.8)]

            def close(self):
                pass

        class _Pose:
            def estimate(self, frame):
                return None

            def close(self):
                pass

        eng = VisionEngine({}, detector=_Det(), pose=_Pose())
        eng.stabilizer = CoordinateStabilizer(window_s=1.5, min_samples=3, max_std_cm=2.0)
        eng._calib = Calib(_scale_T(), 12.0)
        eng._calib_loaded = True
        depth = DepthFrame(np.full((480, 640), 1000, dtype=np.uint16), _intr())
        outs = []
        for i in range(4):
            p = eng.process(type("F", (), {"shape": (480, 640, 3)})(),
                            now=0.1 * i, depth=depth)
            outs.append(p["detections"][0])
        self.assertEqual(outs[0]["n_samples"], 1)
        self.assertFalse(outs[0]["stable"])
        self.assertEqual(outs[-1]["n_samples"], 4)
        self.assertTrue(outs[-1]["stable"])
        self.assertIn("std_cm", outs[-1])


class TestRelocalizeMath(unittest.TestCase):
    """方案1（无标记建图/重定位）里不依赖 cv2 的数学部分。"""

    def test_color_intrinsics_from_fov(self):
        from lamp_host.vision.relocalize import color_intrinsics
        fx, fy, cx, cy = color_intrinsics(640, 480, 80.9, 51.7)
        self.assertAlmostEqual(
            fx, 320.0 / math.tan(math.radians(80.9) / 2.0), places=6)
        self.assertAlmostEqual(
            fy, 240.0 / math.tan(math.radians(51.7) / 2.0), places=6)
        self.assertEqual((cx, cy), (320.0, 240.0))

    def test_T_from_pnp_roundtrip(self):
        if np is None:
            self.skipTest("需要 numpy")
        from lamp_host.vision.relocalize import T_from_pnp
        ang = math.radians(30.0)
        R = np.array([[math.cos(ang), 0.0, math.sin(ang)],
                      [0.0, 1.0, 0.0],
                      [-math.sin(ang), 0.0, math.cos(ang)]])
        t_cm = np.array([50.0, -20.0, 900.0])
        T = T_from_pnp(R, t_cm)
        for p in (np.array([10.0, 20.0, -5.0]),
                  np.array([-40.0, 5.0, 3.0])):
            cam_mm = (R @ p + t_cm) * 10.0      # pnP 给「桌点→相机 cm」
            out = (T @ np.append(cam_mm, 1.0))[:3]
            for got, want in zip(out, p):
                self.assertAlmostEqual(got, want, places=6)


if __name__ == "__main__":
    unittest.main()
