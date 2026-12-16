"""arm_viewer 的黄金用例：把 Python 镜像锁在固件 C++ 的行为上。

用例来源：esp32/test/test_core/test_main.cpp。若固件运动学改了而这里没改，
这些测试必须红——这是防止"工具说可达、固件说不可达"的唯一办法。
"""
import math
import unittest

from tools.arm_viewer.bridge import (
    ArmBridge, DEFAULT_BOUNDS, FIRMWARE_JOINT_LIMITS, desk_height, limits_state,
    parse_arrived, parse_get, pose_bounds, simulated_state,
)
from tools.arm_viewer.server import create_app
from tools.arm_viewer.kinematics import (
    L4_DEFAULT, JointAngles, WorldPose, forward, inverse, inverse_nearest_pitch,
    link4, set_link4, within_limits,
)


class TestKinematicsGolden(unittest.TestCase):
    def tearDown(self):
        set_link4(L4_DEFAULT)

    def test_fk_ik_roundtrip(self):
        # 与固件 test_fk_ik_roundtrip 同一组关节角
        cases = [
            (0.0, 45.0, -45.0, -30.0),
            (30.0, 60.0, -60.0, 0.0),
            (-20.0, 100.0, -20.0, -30.0),
            (45.0, 80.0, -70.0, 20.0),
        ]
        for base, shoulder, elbow, wrist in cases:
            joints = JointAngles(base, shoulder, elbow, wrist)
            pose = forward(joints)
            result = inverse(pose)
            self.assertEqual("OK", result.status, (joints, pose, result.status))
            for got, want in zip(result.joints.as_list(), joints.as_list()):
                self.assertAlmostEqual(want, got, delta=0.05)
            self.assertAlmostEqual(pose.pitch, result.achieved_pitch, delta=0.05)

    def test_pitch_is_accumulated(self):
        j = JointAngles(0.0, 90.0, -30.0, -60.0)
        self.assertAlmostEqual(0.0, forward(j).pitch, delta=0.01)
        j.wrist = -90.0
        self.assertAlmostEqual(-30.0, forward(j).pitch, delta=0.01)

    def test_out_of_reach(self):
        r = inverse(WorldPose(120.0, 0.0, 10.0, -30.0))
        self.assertEqual("OUT_OF_REACH", r.status)

    def test_degenerate_target_rejected(self):
        r = inverse(WorldPose(1.0, 0.0, 3.0, -30.0))
        self.assertNotEqual("OK", r.status)

    def test_invalid_input(self):
        r = inverse(WorldPose(float("nan"), 0.0, 10.0, -30.0))
        self.assertEqual("INVALID_INPUT", r.status)

    def test_link4_rejects_garbage(self):
        set_link4(L4_DEFAULT)
        set_link4(-5.0)
        self.assertAlmostEqual(L4_DEFAULT, link4(), delta=1e-3)
        set_link4(500.0)
        self.assertAlmostEqual(L4_DEFAULT, link4(), delta=1e-3)

    def test_current_firmware_pose_roundtrip(self):
        # 2026-12-14 实机 get 回读：pose=(15,0,3) pitch=-49
        joints = JointAngles(0.0, 115.7, -88.5, -76.2)
        pose = forward(joints)
        self.assertAlmostEqual(15.0, pose.x, delta=0.15)
        self.assertAlmostEqual(0.0, pose.y, delta=0.15)
        self.assertAlmostEqual(3.0, pose.z, delta=0.15)
        self.assertAlmostEqual(-49.0, pose.pitch, delta=0.15)

    def test_pose_command_pitch_fallback(self):
        # D(15,0,15) -> W(15,0,3)：请求 -30，固件实际退让到 -49
        r = inverse_nearest_pitch(WorldPose(15.0, 0.0, 3.0, -30.0))
        self.assertEqual("OK", r.status)
        self.assertAlmostEqual(-49.0, r.achieved_pitch, delta=0.6)
        self.assertTrue(all(math.isfinite(v) for v in r.joints.as_list()))
        ok, _ = within_limits(r.joints)
        self.assertTrue(ok)


class TestBridgeParsing(unittest.TestCase):
    SAMPLE = (
        "state=IDLE  pose=(15.0, 0.0, 3.0)cm  pitch=-49.0\n"
        "   base=0.0  shoulder=115.7  elbow=-88.5  wrist=-76.2  ik=OK\n"
        "OK get\n"
    )

    def test_parse_get(self):
        state = parse_get(self.SAMPLE)
        self.assertIsNotNone(state)
        self.assertEqual("IDLE", state["state"])
        self.assertAlmostEqual(15.0, state["pose"]["x"])
        self.assertAlmostEqual(-49.0, state["pose"]["pitch"])
        self.assertAlmostEqual(115.7, state["joints"]["shoulder"])
        self.assertEqual("OK", state["ik"])
        self.assertTrue(state["connected"])

    def test_parse_get_incomplete(self):
        self.assertIsNone(parse_get("OK get\n"))
        self.assertIsNone(parse_get("state=IDLE\n"))

    def test_parse_arrived(self):
        ev = parse_arrived("EVT arm.arrived 15.0 0.0 3.0 -49.0")
        self.assertAlmostEqual(15.0, ev["x"])
        self.assertAlmostEqual(-49.0, ev["pitch"])
        self.assertIsNone(parse_arrived("OK pose"))

    def test_demo_state_is_usable_without_hardware(self):
        state = simulated_state()
        self.assertEqual("demo", state["source"])
        self.assertFalse(state["connected"])
        bridge = ArmBridge(None)
        got = bridge.poll()
        self.assertEqual("demo", got["source"])
        self.assertEqual(state["joints"], got["joints"])
        bridge.close()

    def test_bridge_never_sends_motion(self):
        # poll() 唯一的写操作必须是 get；这里用假串口对象锁住这条约定
        class FakeSerial:
            in_waiting = 0
            def __init__(self): self.writes = []
            def read(self, n): return b""
            def write(self, data): self.writes.append(data)
        b = ArmBridge(None)
        b._serial = FakeSerial()
        b.poll(wait_s=0.01)
        self.assertEqual([b"get\n"], b._serial.writes)

    def test_move_to_is_explicit_and_uses_desk_frame(self):
        """只有显式 move_to 才写 pose；z 用桌面系，内部换算成固件系。"""
        class FakeSerial:
            in_waiting = 0
            def __init__(self): self.writes = []
            def read(self, n): return b""
            def write(self, data): self.writes.append(data)
            def close(self): pass
        b = ArmBridge(None)
        b._serial = FakeSerial()
        b.poll(wait_s=0.01)
        h = desk_height()
        out = b.move_to(18.0, 5.0, 16.0, -45.0, 1200)
        self.assertTrue(out["sent"])
        self.assertEqual(f"pose 18.0 5.0 {16.0 - h:.1f} -45.0 1200\n",
                         b._serial.writes[-1].decode())
        self.assertEqual(2, len(b._serial.writes))     # get + 一次 pose，不多发
        self.assertAlmostEqual(16.0 - h, out["w_pose"][2], delta=1e-6)
        b.poll(wait_s=0.01)
        self.assertEqual(b"get\n", b._serial.writes[-1])

        # ms=0 不写 TIME_MS：固件按 vmax/amax 自动规划梯形曲线，起停平滑
        out = b.move_to(18.0, 0.0, 16.0, -45.0, 0)
        self.assertEqual(f"pose 18.0 0.0 {16.0 - h:.1f} -45.0\n",
                         b._serial.writes[-1].decode())

    def test_move_to_rejects_out_of_bounds(self):
        class FakeSerial:
            in_waiting = 0
            def __init__(self): self.writes = []
            def read(self, n): return b""
            def write(self, data): self.writes.append(data)
        b = ArmBridge(None)
        b._serial = FakeSerial()
        for bad in ({"z": 99.0}, {"x": -50.0}, {"y": 80.0}, {"pitch": 45.0}):
            args = {"x": 15.0, "y": 0.0, "z": 15.0, "pitch": -30.0} | bad
            with self.assertRaises(ValueError):
                b.move_to(args["x"], args["y"], args["z"], args["pitch"])
        self.assertEqual([], b._serial.writes)
        self.assertIn("z", pose_bounds())
        self.assertEqual((10.0, 34.2), pose_bounds()["z"])


class TestFixedLimits(unittest.TestCase):
    """安全限位固定：z 下限 10（桌面保护），其余取逆运动学可达的最大范围。"""

    def test_fixed_bounds(self):
        self.assertEqual((0.0, 37.0), DEFAULT_BOUNDS["x"])
        self.assertEqual((-37.0, 37.0), DEFAULT_BOUNDS["y"])
        self.assertEqual((10.0, 34.2), DEFAULT_BOUNDS["z"])
        self.assertEqual((-77.3, 0.0), DEFAULT_BOUNDS["pitch"])
        self.assertEqual({k: list(v) for k, v in DEFAULT_BOUNDS.items()},
                         {k: list(v) for k, v in pose_bounds().items()})
        st = limits_state()
        self.assertEqual({k: list(v) for k, v in FIRMWARE_JOINT_LIMITS.items()}, st["joints"])
        self.assertEqual({k: list(v) for k, v in DEFAULT_BOUNDS.items()}, st["bounds"])

    def test_bounds_are_reachable_inside_not_outside(self):
        h = desk_height()
        # 边界内侧 IK 可解
        for x, y, z, pitch in [(37.0, 0.0, 14.9, 0.0), (0.0, 37.0, 14.9, 0.0),
                               (17.7, 0.0, 34.2, 0.0)]:
            r = inverse(WorldPose(x, y, z - h, pitch))
            self.assertEqual("OK", r.status, (x, y, z, pitch, r.status))
        # 超出最大值一点点就无解
        self.assertNotEqual("OK", inverse(WorldPose(37.1, 0.0, 14.9 - h, 0.0)).status)
        self.assertNotEqual("OK", inverse(WorldPose(17.7, 0.0, 34.3 - h, 0.0)).status)
        self.assertNotEqual("OK", inverse(WorldPose(15.0, 0.0, 10.0 - h, -77.4)).status)

    def test_pitch_bound_reachable_at_bottom(self):
        # z=10、pitch=-77.3 处刚好可解（对应关节角 肩90 / 肘-77.3 / 腕-90）
        h = desk_height()
        j = JointAngles(0.0, 90.0, -77.3, -90.0)
        pose = forward(j)
        ok, _ = within_limits(j)
        self.assertTrue(ok)
        self.assertAlmostEqual(10.0, pose.z + h, delta=0.06)
        self.assertGreaterEqual(pose.pitch, -77.3 - 1e-6)
        self.assertEqual("OK", inverse(WorldPose(pose.x, pose.y, pose.z, pose.pitch)).status)


class TestMoveJoint(unittest.TestCase):
    def _bridge_with_get(self):
        class FakeSerial:
            in_waiting = 0
            def __init__(self): self.writes = []
            def read(self, n): return b""
            def write(self, data): self.writes.append(data)
        b = ArmBridge(None)
        b._serial = FakeSerial()
        # 让 poll 拿到一个已知姿态：其余三轴必须原样保留
        b.poll = lambda wait_s=0.35: {
            "joints": {"base": 12.0, "shoulder": 90.0, "elbow": -45.0, "wrist": -76.2},
            "connected": True, "state": "IDLE", "pose": {}, "ik": "OK", "ts": 0,
        }
        return b

    def test_move_joint_only_changes_wrist(self):
        b = self._bridge_with_get()
        out = b.move_joint("wrist", -60.0)
        self.assertEqual("joint 12.0 90.0 -45.0 -60.0\n", b._serial.writes[-1].decode())
        self.assertEqual(-60.0, out["joints"]["wrist"])
        self.assertEqual(12.0, out["joints"]["base"])

    def test_move_joint_rejects_bad_angle(self):
        b = self._bridge_with_get()
        with self.assertRaises(ValueError):
            b.move_joint("wrist", -120.0)
        self.assertEqual([], b._serial.writes)

    def test_move_joint_respects_firmware_limit(self):
        b = self._bridge_with_get()
        with self.assertRaises(ValueError):
            b.move_joint("wrist", 91.0)
        b.move_joint("wrist", 40.0)
        self.assertEqual("joint 12.0 90.0 -45.0 40.0\n", b._serial.writes[-1].decode())


class TestMotionOptIn(unittest.TestCase):
    def test_move_route_absent_by_default(self):
        try:
            app = create_app(None, allow_motion=False)
        except ImportError:
            self.skipTest("未装 fastapi（CI 的 host job 不装查看器依赖）")
        paths = [getattr(r, "path", "") for r in app.routes]
        self.assertIn("/api/state", paths)
        self.assertIn("/api/config", paths)
        self.assertIn("/api/limits", paths)          # 只读查询固定限位
        limits_routes = [r for r in app.routes if getattr(r, "path", "") == "/api/limits"]
        self.assertEqual(["GET"], sorted(
            m for r in limits_routes for m in getattr(r, "methods", ())))
        self.assertNotIn("/api/move", paths)
        self.assertNotIn("/api/joint", paths)        # 单关节下发需要运动开关

    def test_move_route_present_only_with_flag(self):
        try:
            app = create_app(None, allow_motion=True)
        except ImportError:
            self.skipTest("未装 fastapi")
        paths = [getattr(r, "path", "") for r in app.routes]
        self.assertIn("/api/move", paths)
        self.assertIn("/api/joint", paths)
        route = next(r for r in app.routes if getattr(r, "path", "") == "/api/move")
        # Request 若被当成查询参数，端点会直接 422（类型标注必须模块级可解析）
        self.assertEqual([], [p.name for p in route.dependant.query_params])


if __name__ == "__main__":
    unittest.main()
