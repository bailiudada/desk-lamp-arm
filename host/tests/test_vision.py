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

from lamp_host.vision import measurement_fields, statefile
from lamp_host.vision.scene import describe_scene, fallback_action
from lamp_host.vision.base import (Detection, HunchMonitor, NullDetector,
                                   detections_to_ctx, pixel_to_desk)

try:                                    # CI 不装 numpy，深度用例整体跳过
    import numpy as np
    from lamp_host.vision.depth import (Calib, DepthFrame, Intrinsics,
                                        camera_point, sample_depth)
except ModuleNotFoundError:             # pragma: no cover
    np = None
    Calib = DepthFrame = Intrinsics = camera_point = sample_depth = None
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


if __name__ == "__main__":
    unittest.main()
