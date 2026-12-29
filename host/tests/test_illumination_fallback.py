"""桌面系光源备用高度。仅使用内存主控。"""
from dataclasses import replace
import math
import unittest
from unittest.mock import patch

from lamp_host.aim import NoClearAim, plan_pose, plan_shift, plan_spot, spot_on_plane, validate_manual_pose
from lamp_host.config import settings
from lamp_host.link.device_link import DeviceLink
from lamp_host.world import ArmGeometry
from tests.fake_device import MemoryTransport
from tools.arm_viewer.kinematics import WorldPose, inverse


class IlluminationFallbackTests(unittest.TestCase):
    def setUp(self):
        cfg = settings.load(settings.DEFAULT_PATH.with_name("settings.hotspot.yaml"))
        self.bounds = cfg["safety"]["pose_bounds"]
        self.g = ArmGeometry.from_config(cfg)
        self.ordinary = replace(self.g, illumination_fallback_z_cm=None)
        self.wire = MemoryTransport()
        self.link = DeviceLink(self.wire, bounds=self.bounds, geometry=self.g, cmd_timeout=.3)

    def test_explicit_setting_and_safety_limits(self):
        self.assertIsNone(ArmGeometry.from_config({}).illumination_fallback_z_cm)
        self.assertEqual(self.g.illumination_fallback_z_cm, 42)
        for cap in (34.2, 42.1, math.nan, math.inf):
            with self.assertRaises(ValueError):
                replace(self.g, illumination_fallback_z_cm=cap)
        for g, bounds in ((self.ordinary, self.bounds),
                          (self.g, dict(self.bounds, z=(10, 32))),
                          (self.g, dict(self.bounds, x=(22.4, 22.6)))):
            with self.assertRaises(NoClearAim):
                plan_pose(30, 0, 35, -40, geometry=g, bounds=bounds)

    def test_ordinary_solution_wins_even_when_aiming_up_or_already_high(self):
        for goal in ((65, 0, 0), (60, 0, 50)):
            kwargs = dict(bounds=self.bounds, current=(11.7, -1.8, 42, -6.2))
            expected = plan_pose(*goal, -40, geometry=self.ordinary, **kwargs)
            aim = plan_pose(*goal, -40, geometry=self.g, **kwargs)
            self.assertEqual(aim, expected)
            self.assertFalse(aim.height_fallback)
            self.assertLessEqual(aim.pose[2], 34.2)
            self.assertEqual(aim.pose[3] > 0, goal[2] == 50)

    def test_fallback_light_tracking_and_nudge(self):
        goal = (30, 0, 35)
        options = dict(bounds=self.bounds, geometry=self.g)
        with self.link.motion_sequence():
            for index, target in enumerate((goal, (30, 1, 35), (30, 3, 35))):
                starts = self.link.illumination_start()
                if index == 0:
                    aim = plan_pose(*target, -40, starts=starts, **options)
                elif index == 1:
                    aim = plan_spot(target, aim.pose, starts=starts, **options)
                else:
                    aim = plan_shift((30, 1, 35), target, aim.pose, starts=starts, **options)
                self.assertTrue(aim.height_fallback)
                self.link.illuminate(aim, ms=0)
                self.assertTrue(self.link.last_ok)
                wire = tuple(map(float, self.wire.commands[-1].split()[1:5]))
                self.assertEqual(wire, self.g.wire_pose(aim.pose))
                actual = self.g.desk_pose(wire)
                self.assertTrue(34.2 < actual[2] <= 42)
                spot = spot_on_plane(actual, target[2], geometry=self.g, measured=True)
                self.assertLess(math.dist(spot, target), .25)
                j = inverse(WorldPose(*wire)).joints
                self.assertTrue(all(self.g.shade.safe_path(start, j, self.g) for start in starts))
                self.wire.arm.set_joints(*j.as_list())
        self.assertEqual([cmd.split()[0] for cmd in self.wire.commands], ["diag", "pose"] * 3)

    def test_tall_target_uses_physical_pitch_beyond_old_ceiling(self):
        goal = (45,0,70)
        aim = plan_pose(*goal, -40, bounds=self.bounds, geometry=self.g)
        self.assertTrue(45 < aim.pose[3] <= 90)
        self.assertLess(math.dist(spot_on_plane(aim.pose, goal[2], geometry=self.g),goal), .4)
        wire = self.g.wire_pose(aim.pose)
        self.assertTrue(inverse(WorldPose(*wire)).ok)

    def test_manual_extension_requires_opt_in_and_is_not_used_by_ordinary_pose(self):
        aim = plan_pose(30, 0, 40, -40, geometry=self.g, bounds=self.bounds)
        self.assertTrue(aim.height_fallback)
        self.assertLessEqual(self.g.desk_pose(self.g.wire_pose(aim.pose))[2], 42)
        self.assertEqual(validate_manual_pose(aim.pose, self.bounds, self.g), aim.pose)
        with self.assertRaises(ValueError):
            validate_manual_pose(aim.pose, self.bounds, replace(self.g, manual_full_height=False))
        with self.assertRaises(ValueError):
            validate_manual_pose(aim.pose, dict(self.bounds, z=[10, 32]), self.g)
        with self.assertRaises(RuntimeError):
            self.link.manual_pose(aim.pose)
        with self.assertRaises(ValueError):
            self.link.pose(*aim.pose)
        with self.assertRaises(ValueError):
            DeviceLink(self.wire, geometry=self.g).pose(*aim.pose)
        ordinary = DeviceLink(self.wire, bounds=self.bounds, geometry=self.ordinary)
        with self.assertRaises(ValueError):
            ordinary.illuminate(aim)
        for bad in ((12, -1, 42.1, -10), (12, -1, 42, -1), (38, -1, 40, 10)):
            with self.assertRaises(ValueError):
                self.link.illuminate(replace(aim, pose=bad))
        self.assertEqual(self.wire.commands, [])

    def test_encoder_or_path_failure_rejects_motion(self):
        aim = plan_pose(30, 0, 35, -40, geometry=self.g, bounds=self.bounds)
        with self.link.motion_sequence():
            self.link.illumination_start()
            self.wire.arm.encoder["wrist"] = None
            self.link.status()  # 中间插入其他指令，不得复用先前的实测起点。
            with self.assertRaisesRegex(ValueError, "关节回读"):
                self.link.illuminate(aim)
        self.wire.arm.encoder["wrist"] = 1
        with patch.object(type(self.g.shade), "safe_path",
                          lambda guard, start, end, geometry: start.wrist == 0):
            with self.assertRaises(NoClearAim):
                plan_pose(30, 0, 35, -40, geometry=self.g, bounds=self.bounds,
                          starts=self.link.illumination_start())
            with self.assertRaisesRegex(ValueError, "路径"):
                self.link.illuminate(aim)
        self.assertFalse(any(s.startswith("pose ") for s in self.wire.commands))
