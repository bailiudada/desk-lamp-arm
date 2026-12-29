"""大灯罩包络与同步关节路径，全部为离线测试。"""
import math
import unittest
from dataclasses import replace

from lamp_host.shade import Riser, ShadeGuard
from lamp_host.world import ArmGeometry
from tools.arm_viewer.kinematics import JointAngles


class ShadeGuardTests(unittest.TestCase):
    guard = ShadeGuard(radius_cm=3, length_cm=10, base_radius_cm=8, base_height_cm=10,
                       clearance_cm=.5, min_height_cm=2, rear_radius_cm=1, back_cm=1)
    geometry = ArmGeometry(6.41, 4, 3)

    def test_invalid_dimensions_and_inputs(self):
        for field in vars(self.guard):
            for v in (-1, math.inf, math.nan):
                with self.assertRaises(ValueError):
                    replace(self.guard, **{field: v})
            if field != "clearance_cm":
                with self.assertRaises(ValueError):
                    replace(self.guard, **{field: 0})
        self.assertTrue(replace(self.guard, clearance_cm=0).clear(25, 4, 0))
        self.assertFalse(self.guard.clear(25, 4, math.nan))
        self.assertFalse(self.guard.clear(25, 4, 0, extra_cm=-2))
        self.assertFalse(self.guard.safe_path(JointAngles(base=math.nan), JointAngles(), self.geometry))

    def test_desk_and_front_edge_when_tilted_down(self):
        self.assertFalse(self.guard.clear(25, 3.5, 0))
        self.assertTrue(self.guard.clear(25, 3.6, 0))
        self.assertFalse(self.guard.clear(25, 3.6, 0, extra_cm=.2))
        # 俯角 30° 时大口前沿比光源中心低 5 + 3*cos(30°) cm。
        self.assertFalse(self.guard.clear(25, 8, -30))
        self.assertTrue(self.guard.clear(25, 8.2, -30))
        self.assertTrue(self.guard.clear(25, 8, 30))

    def test_invalid_riser_cannot_disable_checks(self):
        box = Riser(26, 16.5, 15.5, 5, 180)
        for key, value in (("length_cm", 0), ("width_cm", -1), ("height_cm", math.inf),
                           ("center_offset_cm", 13), ("yaw_deg", math.nan)):
            with self.assertRaises(ValueError):
                replace(box, **{key: value})
        with self.assertRaises(ValueError):
            replace(self.guard, riser=box)  # 垫座高度不能高于总高

    def test_lowest_z_checks_both_rims_on_the_large_shade(self):
        guard = ShadeGuard(13.6, 16, 8, 10, 2, 16, 4.7, .6)
        self.assertAlmostEqual(guard.lowest_z(26, -30), 26 - 8 - 13.6*math.cos(math.pi/6))
        self.assertAlmostEqual(guard.lowest_z(26, 45), 26 - (.6+4.7)/math.sqrt(2))
        self.assertAlmostEqual(guard.lowest_z(26, -90), 10)
        self.assertAlmostEqual(guard.lowest_z(26, 0), 12.4)
        self.assertFalse(guard.clear(25, 18, -40))
        self.assertTrue(guard.clear(25, 26, -40))

    def test_base_includes_shade_length_and_signed_radius(self):
        self.assertFalse(self.guard.clear(9.4, 10, 0))
        self.assertTrue(self.guard.clear(9.6, 10, 0))
        self.assertFalse(self.guard.clear(-5, 10, 0))
        self.assertFalse(self.guard.clear(-18.4, 10, 0))
        self.assertTrue(self.guard.clear(-18.6, 10, 0))
        self.assertTrue(self.guard.clear(0, 14, 0))

    def test_sloping_shade_can_pass_above_base_corner(self):
        # 外接矩形重叠，斜放后的小口仍能越过底座边角。
        self.assertTrue(self.guard.clear(9, 12, -45))
        self.assertFalse(self.guard.clear(9, 10, -45))
        # 光源恰好在底座上方，大口延伸到底座外。等半径近似会误判。
        self.assertTrue(self.guard.clear(8, 12, 0))
        self.assertFalse(replace(self.guard, rear_radius_cm=3).clear(8, 12, 0))

    def test_path_can_cross_desk_with_both_endpoints_clear(self):
        guard = self.guard
        start, end = JointAngles(0, 0, -80, 80), JointAngles(40, 20, -10, -40)
        for j in (start, end):
            self.assertTrue(guard.safe_path(j, j, self.geometry))
        self.assertFalse(guard.safe_path(start, end, self.geometry))
        self.assertFalse(guard.safe_path(end, start, self.geometry))

    def test_start_below_planning_floor_can_only_lift_if_clear(self):
        guard = ShadeGuard(6, 10, 8, 10, .5, 14, 4, 1)
        low, high = JointAngles(10, 0, -50, 60), JointAngles(-10, 0, -50, 80)
        self.assertFalse(guard.clear(32.9, 9.5, 10))
        self.assertTrue(guard.start_clear(low, self.geometry))
        self.assertFalse(guard.start_clear(replace(low, wrist=50), self.geometry))
        self.assertTrue(guard.safe_path(low, high, self.geometry))
        self.assertFalse(guard.safe_path(high, low, self.geometry))
        self.assertFalse(guard.safe_path(replace(low, wrist=50), high, self.geometry))
        self.assertTrue(guard.safe_path(high, replace(high, base=90), self.geometry))

    def test_mid_path_dip_is_rejected_even_without_contact(self):
        guard = ShadeGuard(3, .5, 8, 10, .5, 6, 2, .6)
        start, end = JointAngles(0, 75, -75, -60), JointAngles(0, 15, -90, 75)
        # 两端离桌 6.05、7.40 cm，运动中间的出光口却低至 5.87 cm。
        self.assertFalse(guard.safe_path(start, end, self.geometry))
        self.assertTrue(replace(guard, min_height_cm=4).safe_path(start, end, self.geometry))
