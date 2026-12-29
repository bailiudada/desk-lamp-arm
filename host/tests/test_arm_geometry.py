"""本机四轴灯的机械几何与协议回归。全程使用内存主控。"""
import math
import time
import unittest
from dataclasses import replace
from unittest.mock import patch

from lamp_host.aim import NoClearAim, plan_pose, plan_spot, spot_on_plane
from lamp_host.brain.agent import objects
from lamp_host.config import settings
from lamp_host.link.device_link import DeviceLink, Event
from lamp_host.runtime import Runtime
from lamp_host.world import ArmGeometry
from lamp_host.shade import illumination_guard
from tests.fake_device import MemoryTransport
from tools.arm_viewer.kinematics import JointAngles, WorldPose, forward, inverse, link4
from tools.arm_viewer.presets import validate_preset
from tools.check_lamp_geometry import fit_side_view, light_pose, predict


def local_config():
    return settings.load(settings.DEFAULT_PATH.with_name("settings.hotspot.yaml"))


def legacy_geometry(g):
    """只用于旧长臂几何的回归样本，不能依赖现场配置的默认安装值。"""
    return ArmGeometry(g.h, 4, 3, g.shade, g.illumination_fallback_z_cm)


def physical_tip(joints, *, legacy=False):
    # 直接从肩轴和三段连杆构造实物，独立于固件 W 坐标以及上位机换算。
    b, s, e, w = map(math.radians, joints.as_list())
    length, normal, mount = (17.7, 4, 0) if legacy else (2.27, 1.92, -25.32)
    a = s + e + w + math.radians(mount)
    r = 10.43*math.cos(s) + 8.9*math.cos(s+e) + length*math.cos(a) - normal*math.sin(a)
    z = 15.5 + 9.3 + 10.43*math.sin(s) + 8.9*math.sin(s+e) + length*math.sin(a) + normal*math.cos(a)
    return r*math.cos(b)+3*math.sin(b), r*math.sin(b)-3*math.cos(b), z, math.degrees(a)


def physical_spot(joints, height, *, legacy=False):
    x, y, z, pitch = physical_tip(joints, legacy=legacy)
    b = math.radians(joints.base)
    shift = (height-z)/math.tan(math.radians(pitch))
    assert shift > 0
    return x + shift*math.cos(b), y + shift*math.sin(b), height


class GeometryTests(unittest.TestCase):
    def setUp(self):
        self.g = ArmGeometry.from_config(local_config())

    def test_config_and_legacy(self):
        self.assertEqual((self.g.h, self.g.light_length, self.g.offset_cm, self.g.right_cm,
                          self.g.outlet_pitch_deg), (21.91, 2.27, 1.92, 3, -25.32))
        self.assertEqual(self.g.illumination_wrist_preference_deg, (-49.2, -23.8))
        self.assertEqual(self.g.illumination_joint_margin_deg, 5)
        self.assertEqual(illumination_guard(self.g).clearance_cm, 4.5)
        self.assertEqual(self.g.shade.clearance_cm, 2)
        self.assertEqual(self.g.shade.radius_cm, 14)
        self.assertEqual(self.g.shade.length_cm, 16)
        self.assertAlmostEqual(self.g.shoulder_height_cm, 24.8)
        self.assertAlmostEqual(self.g.shade.base_height_cm, 25.5)
        self.assertEqual(local_config()["world"]["desk_height_cm"], 12)
        legacy = ArmGeometry.from_config({"world": {"desk_height_cm": 12}})
        self.assertEqual(legacy.wire_pose((20, 1, 18, -35)), (20, 1, 6, -35))
        unshifted = ArmGeometry(6.41, 4)
        self.assertEqual(unshifted.wire_pose((21.9, 0, 17.9, -30)), (19.9, 0, 8, -30))
        for bad in ({"shoulder_height_cm": -1}, {"outlet_offset_cm": math.nan},
                    {"outlet_right_cm": math.inf}):
            with self.assertRaises(ValueError):
                ArmGeometry.from_config({"world": bad})

    def test_real_encoder_and_desk_readings(self):
        # 固定实测区间。用实际记录验证光源与光线，不用被测正解生成期望值。
        self.assertEqual(link4(), 17.7)
        for j, center, interval in [
            (JointAngles(3.4, 58.3, -60, -23.8), (18, 33), (43, 48)),
            (JointAngles(3.1, 58.3, -32.2, -49.2), (16, 37), (43, 53)),
        ]:
            tip = light_pose(self.g, j)
            self.assertLess(math.dist((tip[0], tip[2]), center), 1)
            spot = spot_on_plane(tip, geometry=self.g, measured=True)
            self.assertTrue(interval[0] <= spot[0] <= interval[1])
            self.assertGreater(predict(legacy_geometry(self.g), [j])[0][0], 90)
            wire = self.g.wire_pose(tip)
            expected = forward(j)
            self.assertEqual(wire, tuple(round(q, 1) for q in
                             (expected.x, expected.y, expected.z, expected.pitch)))

    def test_automatic_wrist_preference_is_soft_and_uses_quantized_pose(self):
        starts = (JointAngles(3.8,60,-30,-50), JointAngles(3.1,58.3,-32.2,-49.2))
        def wrist(model, goal):
            aim = plan_pose(*goal, -40, geometry=model, bounds={}, starts=starts)
            return inverse(WorldPose(*model.wire_pose(aim.pose))).joints.wrist
        lo, hi = self.g.illumination_wrist_preference_deg
        self.assertTrue(lo <= wrist(self.g, (48,0,0)) <= hi)
        self.assertLess(wrist(replace(self.g, illumination_wrist_preference_deg=None),
                              (48,0,0)), lo)
        self.assertGreater(wrist(self.g, (45,0,70)), hi)
        for key, value in [("illumination_wrist_preference_deg", [-23,-49]),
                           ("illumination_wrist_preference_deg", [1, math.inf]),
                           ("illumination_joint_margin_deg", math.nan),
                           ("illumination_shade_margin_cm", -1)]:
            with self.assertRaises(ValueError):
                ArmGeometry.from_config({"safety": {key:value}})

    def test_unsafe_nominal_solution_replanned_and_not_sent(self):
        t = MemoryTransport()
        t.arm.set_joints(3.8,60,-30,-50)
        t.arm.encoder.update(base=3.1,shoulder=58.3,elbow=-32.2,wrist=-49.2)
        link = DeviceLink(t, geometry=self.g)
        nominal = replace(self.g, illumination_shade_margin_cm=0, illumination_joint_margin_deg=0,
                          illumination_wrist_preference_deg=None)
        with link.motion_sequence():
            starts = link.illumination_start()
            unsafe = plan_pose(45,0,0,-40,geometry=nominal,bounds={},starts=starts)
            j = inverse(WorldPose(*nominal.wire_pose(unsafe.pose))).joints
            guard = illumination_guard(self.g)
            self.assertTrue(guard.destination_clear(j, self.g))
            self.assertFalse(guard.illumination_path(starts,j,self.g))
            with self.assertRaisesRegex(ValueError, "路径"):
                link.illuminate(unsafe)
            self.assertEqual(t.commands, ["diag"])
            aim = plan_pose(45,0,0,-40,geometry=self.g,bounds={},starts=starts)
            link.illuminate(aim)
            self.assertTrue(link.last_ok)
            self.assertEqual(len(t.commands), 2)
            self.assertEqual(t.commands[1].split()[0], "pose")
            actual = inverse(WorldPose(*map(float, t.commands[1].split()[1:5]))).joints
            self.assertTrue(guard.illumination_path(starts,actual,self.g))
            self.assertLess(math.dist(physical_spot(actual,0),(45,0,0)),.25)
            with self.assertRaises(NoClearAim):
                plan_pose(40,0,0,-40,geometry=self.g,bounds={},starts=starts)

    def test_riser_translates_only_arm_and_only_once(self):
        old = replace(self.g, h=6.41)
        wire = (19.9, 6.5, 8.0, -30)
        x, y, z, pitch = old.desk_pose(wire)
        new = self.g.desk_pose(wire)
        self.assertEqual(new[:2], (x, y))
        self.assertAlmostEqual(new[2] - z, 15.5)
        self.assertEqual(new[3], pitch)
        self.assertEqual(self.g.wire_pose(new), wire)
        self.assertEqual(self.g.wire_pose((x, y, z, pitch))[2], -7.5)

    def test_box_position_and_mid_turn_corner(self):
        self.g = legacy_geometry(self.g)
        guard = self.g.shade
        for yaw, lo, hi in [(0, -18, 8), (90, -8.25, 8.25), (180, -8, 18)]:
            center, radius = guard.riser.projection(math.radians(yaw))
            self.assertAlmostEqual(center-radius, lo)
            self.assertAlmostEqual(center+radius, hi)
        # 两个端点均有足够间隙，但中途灯罩会扫过盒角的保护区。
        start = JointAngles(0, 74, -54, -90)
        end = replace(start, base=90)
        self.assertTrue(guard.destination_clear(start, self.g))
        self.assertTrue(guard.destination_clear(end, self.g))
        self.assertFalse(guard.start_clear(replace(start, base=45), self.g))
        self.assertFalse(guard.safe_path(start, end, self.g))
        self.assertTrue(replace(guard, riser=None).safe_path(start, end, self.g))

    def test_normal_rotates_with_base_and_pitch(self):
        for yaw in (-90, -30, 0, 35, 90):
            for pitch in (-60, -30, 0, 30, 45):
                with self.subTest(yaw=yaw, pitch=pitch):
                    joints = JointAngles(yaw, 75, -60, pitch-15)
                    ref = forward(joints)
                    w = ref.x, ref.y, ref.z, ref.pitch
                    tip = physical_tip(joints)
                    for got, want in zip(self.g.desk_pose(w), tip):
                        self.assertAlmostEqual(got, want, places=6)
                    wire = self.g.wire_pose(tip)
                    self.assertEqual(wire, tuple(round(v, 1) for v in w))
                    ik = inverse(WorldPose(*wire))
                    self.assertTrue(ik.ok)
                    self.assertLess(math.dist(physical_tip(ik.joints)[:3], tip[:3]), .1)

    def test_radial_crossing_never_sent(self):
        transport = MemoryTransport()
        link = DeviceLink(transport, geometry=self.g)
        for r in (0, 1, 2.01, 3):
            with self.assertRaises(ValueError):
                link.pose(r, 0, 18, -30)
        self.assertEqual(transport.commands, [])

    def test_side_measurements_predict_home_but_disagree_with_phone_log(self):
        home = JointAngles()
        trial = fit_side_view(self.g, home, 8, 46, 40.5, 61.5, 16)
        x, y, z, pitch = light_pose(trial, home)
        self.assertAlmostEqual(x, 8)
        self.assertAlmostEqual(y, -3)
        self.assertAlmostEqual(z, 46)
        self.assertAlmostEqual(z+16*math.sin(math.radians(pitch)), 51)
        self.assertAlmostEqual(trial.light_length, 3.02, delta=.01)
        self.assertAlmostEqual(trial.offset_cm, 3.72, delta=.01)
        self.assertAlmostEqual(trial.outlet_pitch_deg, -26.8, delta=.02)
        log_sample = JointAngles(1,109.7,-71.3,-86.4)
        nominal, _ = predict(legacy_geometry(self.g), [log_sample])
        fitted, blocked = predict(trial, [log_sample])
        self.assertAlmostEqual(nominal[0], 45.04, delta=.03)
        self.assertLess(fitted[0], 20)
        self.assertEqual(blocked, 1)
        self.assertFalse(trial.shade.safe_path(home, log_sample, trial))
        self.assertEqual(self.g.light_length, 2.27)
        self.assertEqual(predict(self.g, [log_sample])[1], 1)
        measured = fit_side_view(self.g,home,8,46,40.5,61.5,math.hypot(12,5),wrist=(6,41))
        self.assertAlmostEqual(measured.outlet_pitch_deg, math.degrees(math.atan2(5,12))-45)
        self.assertAlmostEqual(measured.light_length, (2*12+5*5)/13)
        self.assertAlmostEqual(measured.offset_cm, (5*12-2*5)/13)
        with self.assertRaises(ValueError):
            fit_side_view(self.g, home, 8, 46, 40.5, 61.5, 2)

    def test_independent_optical_axis_roundtrip_and_rim_height(self):
        g = replace(legacy_geometry(self.g), outlet_length_cm=12, offset_cm=3, outlet_pitch_deg=-8.5)
        for j in [JointAngles(26,100,-60,-74), JointAngles(-45,90,-40,-20)]:
            b,s,e,w = map(math.radians, j.as_list())
            a = s+e+w-math.radians(8.5)
            r = 10.43*math.cos(s)+8.9*math.cos(s+e)+12*math.cos(a)-3*math.sin(a)
            z = 24.8+10.43*math.sin(s)+8.9*math.sin(s+e)+12*math.sin(a)+3*math.cos(a)
            want = (r*math.cos(b)+3*math.sin(b), r*math.sin(b)-3*math.cos(b), z, math.degrees(a))
            for got, expected in zip(light_pose(g,j), want):
                self.assertAlmostEqual(got, expected)
            ref = forward(j)
            self.assertEqual(g.wire_pose(want), tuple(round(q,1) for q in
                             (ref.x,ref.y,ref.z,ref.pitch)))
            self.assertAlmostEqual(g.shade.lowest_z(*want[2:]), min(
                z-.6*math.sin(a)-4.7*math.cos(a), z+16*math.sin(a)-14*math.cos(a)))
        for goal in [(48,0,0),(60,-10,8),(50,8,30)]:
            aim = plan_pose(*goal,-40,geometry=g,bounds={},starts=(JointAngles(),))
            j = inverse(WorldPose(*g.wire_pose(aim.pose))).joints
            self.assertTrue(g.shade.safe_path(JointAngles(),j,g))
            self.assertAlmostEqual(light_pose(g,j)[3],aim.pose[3])
            self.assertLess(math.dist(spot_on_plane(light_pose(g,j),goal[2],
                                                    geometry=g,measured=True),goal),.4)

    def test_light_and_local_tracking_on_physical_model(self):
        for goal in [(68, -15.6, 0), (65, 0, 2), (45, 2, 12), (50, 10, 42)]:
            with self.subTest(goal=goal):
                aim = plan_pose(*goal, -40, geometry=self.g, bounds={})
                ik = inverse(WorldPose(*self.g.wire_pose(aim.pose)))
                self.assertTrue(ik.ok)
                tip = physical_tip(ik.joints)
                hit = physical_spot(ik.joints, goal[2])
                self.assertLess(math.dist(spot_on_plane(tip, goal[2], geometry=self.g,
                                                        measured=True), hit), 1e-6)
                self.assertLess(math.dist(hit, goal), .25)
                self.assertGreaterEqual(math.dist(tip[:3], goal), 18)
                self.assertGreater(self.g.shade.lowest_z(*tip[2:]), 2)
                self.assertEqual(tip[3] > 0, goal[2] == 42)
        aim = plan_pose(65, 0, 2, -40, geometry=self.g, bounds={})
        next_goal = 65, 1.5, 2
        moved = plan_spot(next_goal, aim.pose, geometry=self.g, bounds={}, local_only=True)
        ik = inverse(WorldPose(*self.g.wire_pose(moved.pose)))
        self.assertLess(math.dist(physical_spot(ik.joints, 2), next_goal), .25)

    def test_riser_restores_near_desk_goals_without_lowering_clearance(self):
        self.g = legacy_geometry(self.g)
        old = replace(self.g, h=6.41, shade=replace(self.g.shade, base_height_cm=10.0, riser=None))
        for goal in [(41.6, -15.6, -1.1), (35, 0, 2), (35, 2, 12)]:
            with self.assertRaises(NoClearAim):
                plan_pose(*goal, -40, geometry=old, bounds={})
            aim = plan_pose(*goal, -40, geometry=self.g, starts=(JointAngles(),), bounds={})
            j = inverse(WorldPose(*self.g.wire_pose(aim.pose))).joints
            self.assertLess(math.dist(physical_spot(j, goal[2], legacy=True), goal), .25)
            self.assertGreater(self.g.shade.lowest_z(*physical_tip(j, legacy=True)[2:]), 2.5)

    def test_legacy_preset_cannot_put_rim_through_clearance(self):
        self.g = legacy_geometry(self.g)
        unsafe = dict(x=26.6, y=-10.2, z=22.9, pitch=-39.8)
        with self.assertRaisesRegex(ValueError, "灯罩"):
            validate_preset(dict(name="test", steps=[unsafe]), check_reach=True, geometry=self.g)
        saved = dict(unsafe, pitch=-2.9)
        adjusted = validate_preset(dict(name="test", steps=[saved]), adjust=True,
                                   check_reach=True, geometry=self.g)
        step = adjusted["steps"][0]
        self.assertGreater(self.g.shade.lowest_z(step["z"], step["pitch"]), 2.5)
        self.assertEqual(saved["pitch"], -2.9)

    def test_presets_use_the_same_tip_as_manual_control(self):
        step = dict(x=18, y=-3, z=33, pitch=-50)
        preset = validate_preset(dict(name="test", steps=[step]), check_reach=True,
                                 adjust=True, geometry=self.g)
        for key in step:
            self.assertEqual(preset["steps"][0][key], step[key])


class AutomaticLightingTests(unittest.TestCase):
    def setUp(self):
        self.rt = Runtime(local_config(), with_panel=False, manual_only=True, connect_device=False)
        self.g = self.rt.geometry
        self.wire = MemoryTransport()
        self.rt.link = DeviceLink(self.wire, geometry=self.g, cmd_timeout=.3,
                                  bounds=self.rt.pose_bounds)
        self.tr = self.rt.tracking
        self.item = dict(name="手机", id="session-1", valid=True, stable=True, status="stable",
                         x=65, y=0, z=0, age_s=0, coord_age_s=0)

    def dispatch(self, name="arm.point_at", **args):
        with self.rt.link.motion_sequence():
            return self.rt._dispatch(name, args)

    def poses(self):
        return [s for s in self.wire.commands if s.startswith("pose ")]

    def arrive(self):
        target = WorldPose(*map(float, self.poses()[-1].split()[1:5]))
        ik = inverse(target)
        self.assertTrue(ik.ok)
        start = JointAngles(**self.wire.arm.joints)
        self.assertTrue(self.g.shade.safe_path(start, ik.joints, self.g))
        self.wire.arm.set_joints(*ik.joints.as_list())
        return ik.joints

    def start(self, x=65, y=0):
        self.item.update(x=x, y=y)
        self.rt.ctx.set_objects([self.item])
        with patch.object(self.rt, "refresh_vision"):
            ok, detail = self.dispatch(target="手机", object_id="session-1", _auto=False)
        self.assertTrue(ok, detail)
        j = self.arrive()
        self.assertLess(math.dist(physical_spot(j, 0), (x, y, 0)), .3)
        self.wire.commands.clear()

    def tick(self, x, y=0, z=0):
        def read(path, frame):
            frame.update(ts=time.time())
            return [dict(self.item, x=x, y=y, z=z)]
        with patch("lamp_host.tracking.read_detections", side_effect=read):
            self.tr.target.next_check = 0
            self.tr.tick()

    def test_phone_trace_is_reachable_after_lift(self):
        self.rt.ctx.set_objects([dict(self.item, x=45, y=-12.4, z=-.6)])
        self.assertEqual(objects(self.rt)[0]["aim_status"], "reachable")
        ok, detail = self.dispatch(x=45, y=-12.4, z=-.6)
        self.assertTrue(ok, detail)
        joints = self.arrive()
        self.assertLess(math.dist(physical_spot(joints, -.6), (45, -12.4, -.6)), .25)

    def test_block_near_target_and_explain_why(self):
        self.rt.ctx.set_objects([dict(self.item, x=18, y=0, z=0)])
        obj = objects(self.rt)[0]
        self.assertEqual(obj["aim_status"], "blocked")
        self.assertIn("灯罩", obj["reason"])
        ok, msg = self.dispatch(x=18, y=0, z=0)
        self.assertFalse(ok)
        self.assertIn("保持原位", msg)
        self.assertEqual(self.poses(), [])

    def test_no_command_without_matching_measurement_or_safe_start(self):
        for measured in (None, 8):
            self.wire.arm.encoder["wrist"] = measured
            self.assertFalse(self.dispatch(x=70, y=0, z=0)[0])
        self.wire.arm.encoder.clear()
        self.wire.arm.l4 = 16.5
        self.assertFalse(self.dispatch(x=70, y=0, z=0)[0])
        self.wire.arm.l4 = 17.7
        self.wire.arm.set_joints(0, 60, -80, -50)
        ok, msg = self.dispatch(x=70, y=0, z=0)
        self.assertFalse(ok)
        self.assertIn("当前灯罩", msg)
        self.assertFalse(self.poses())

    def test_both_commanded_and_measured_paths_are_required(self):
        self.wire.arm.encoder["base"] = 1.5
        with patch.object(type(self.g.shade), "safe_path",
                          lambda guard, start, end, geometry: start.base == 0):
            self.assertFalse(self.dispatch(x=65, y=0, z=0)[0])
        self.assertFalse(self.poses())

    def test_tracking_holds_and_then_raises_light_again(self):
        self.start(43)
        low = self.tr.target.pose[2]
        self.tick(40)
        self.assertIn("保持原位", self.tr.target.state)
        self.assertFalse(self.poses())
        self.assertEqual(self.tr.target.xyz, (43, 0, 0))
        for x in (44, 46, 50, 55):
            self.tick(x)
            if x == 44:
                continue
            j = self.arrive()
            self.assertEqual(self.tr.target.state, "跟踪中")
            self.assertLess(math.dist(physical_spot(j, 0), (x, 0, 0)), .35)
            tip = physical_tip(j)
            self.assertGreater(self.g.shade.lowest_z(*tip[2:]), 2.5)
        self.assertGreater(self.tr.target.pose[2], low+2)

    def test_tracking_avoids_shortcut_through_near_zone(self):
        # 直线中点 (38,0) 无解，半径约 48 cm 的弧线仍能绕过盒角。
        with self.assertRaises(NoClearAim):
            plan_pose(38, 0, 0, -40, geometry=self.g, bounds={})
        self.start(38, -30)
        for _ in range(30):
            old = self.tr.target.xyz
            n = len(self.poses())
            self.tick(38, 30)
            self.assertLessEqual(math.dist(old, self.tr.target.xyz), 5.0001)
            if len(self.poses()) > n:
                self.arrive()
            if math.dist(self.tr.target.xyz, (38,30,0)) < 1.2:
                break
        self.assertLess(math.dist(self.tr.target.xyz, (38,30,0)), 1.2)

    def test_nudge_and_offset_tracking_use_the_same_guard(self):
        self.start(50)
        ok, msg = self.dispatch("arm.nudge_spot", direction="left", distance_cm=3)
        self.assertTrue(ok, msg)
        j = self.arrive()
        self.assertLess(math.dist(physical_spot(j, 0), (50, 3, 0)), .25)
        self.tick(54)
        self.assertLess(math.dist(physical_spot(self.arrive(), 0), (54, 3, 0)), .25)
        self.wire.commands.clear()
        self.assertFalse(self.dispatch("arm.nudge_spot", direction="backward", distance_cm=20)[0])
        self.wire.arm.encoder["elbow"] = None
        self.assertFalse(self.dispatch("arm.center_spot")[0])
        self.tick(57)
        self.assertFalse(self.poses())
        self.assertEqual(self.tr.target.offset, (0, 3))

    def test_pickup_at_30cm_reaches_goal_and_reports_each_step(self):
        self.start(45)
        for i in range(8):
            n = len(self.poses())
            self.tick(45, 0, 30)
            if len(self.poses()) > n:
                self.arrive()
            snap = self.tr.snapshot()
            self.assertEqual(snap["observed_xyz"], (45,0,30))
            self.assertEqual(snap["remaining_cm"], 30-snap["goal_xyz"][2])
            if i == 2:
                self.assertEqual(snap["goal_xyz"][2], 5)
        self.assertEqual(snap["goal_xyz"], (45,0,30))
        self.assertTrue(30 < snap["pose"][2] <= 34.2)
        self.assertLess(snap["pose"][3], 0)
        self.assertLess(math.dist(spot_on_plane(snap["pose"], 30, geometry=self.g),
                                  (45,0,30)), .3)

    def test_still_feedback_is_real_joint_based_and_read_only_once(self):
        self.start(65)
        self.tr.target.feedback_after = time.monotonic()-.1
        self.wire.arm.encoder["wrist"] = self.wire.arm.joints["wrist"]-2
        self.tick(65)
        fb = self.tr.snapshot()["feedback"]
        self.assertAlmostEqual(fb["measured_joints"][3]-fb["commanded_joints"][3], -2)
        self.assertLess(fb["spot_error_cm"], -2)
        self.assertLess(fb["height_error_cm"], -1)
        self.tick(65)
        self.assertEqual(self.wire.commands, ["status", "diag"])

    def test_feedback_does_not_pair_home_or_bad_encoder_with_last_goal(self):
        self.start(65)
        self.tr.target.feedback_after = time.monotonic()-.1
        self.wire.arm.set_joints(0,90,-45,0)
        self.tick(65)
        self.assertIsNone(self.tr.snapshot()["feedback"])
        self.tr.target.feedback_after = time.monotonic()-.1
        self.wire.arm.encoder["shoulder"] = None
        self.tick(65)
        self.assertIsNone(self.tr.snapshot()["feedback"])
        self.assertFalse(self.poses())

    def test_phone_floor_correction_does_not_change_observation_or_positive_height(self):
        self.item.update(z=-1.2)
        self.start(55)
        self.assertEqual(self.tr.snapshot()["observed_xyz"][2], -1.2)
        self.assertEqual(self.tr.snapshot()["goal_xyz"][2], 0)
        self.tick(58, 0, -1.1)
        self.assertLess(math.dist(physical_spot(self.arrive(), 0), (58,0,0)), .25)
        self.assertEqual(self.tr.snapshot()["observed_xyz"][2], -1.1)
        self.assertEqual(self.tr.snapshot()["goal_xyz"][2], 0)
        self.tick(58, 0, 1.6)
        self.assertEqual(self.tr.snapshot()["goal_xyz"][2], 1.6)

    def test_radial_trim_turns_with_target_and_clears_on_lift(self):
        self.start(40,30)
        self.tick(40,30)
        def read(path,frame):
            frame.update(ts=time.time())
            return [dict(self.item, x=40,y=30)]
        with patch("lamp_host.tracking.read_detections", side_effect=read):
            self.assertFalse(self.tr.adjust_radial("wrong",1)[0])
            for step, total in [(1,1), (1,2), (0,0), (-1,-1), (1,0), (1,1)]:
                ok, msg = self.tr.adjust_radial("session-1", step)
                self.assertTrue(ok, msg)
                j = self.arrive()
                want = (40+.8*total, 30+.6*total, 0)
                self.assertLess(math.dist(physical_spot(j, 0), want), .3)
                self.assertEqual(self.tr.snapshot()["radial_cm"], total)
        self.tick(42,27)
        self.arrive()
        snap = self.tr.snapshot()
        self.assertAlmostEqual(math.hypot(*snap["goal_xyz"][:2]), math.hypot(42,27)+1)
        self.tick(42,27,4)
        self.assertEqual(self.tr.snapshot()["radial_cm"], 0)
        self.assertFalse(self.tr.snapshot()["radial_ready"])
        self.assertEqual(self.tr.snapshot()["goal_xyz"], (42,27,4))

    def test_radial_trim_does_not_act_on_missing_target_or_bad_encoder(self):
        self.start(50)
        self.tick(50)
        with patch("lamp_host.tracking.read_detections", return_value=[]):
            self.assertFalse(self.tr.adjust_radial("session-1", 1)[0])
        self.wire.arm.encoder["wrist"] = None
        self.assertFalse(self.tr.adjust_radial("session-1", 1)[0])
        self.assertFalse(self.poses())
        self.assertEqual(self.tr.snapshot()["radial_cm"], 0)


class PanelGeometryTests(unittest.TestCase):
    def setUp(self):
        try:
            from fastapi.testclient import TestClient
            from lamp_host.panel.app import PanelRuntime
        except ImportError as exc:
            self.skipTest(str(exc))
        self.transport = MemoryTransport()
        cfg = local_config()
        rt = Runtime(cfg, with_panel=False, manual_only=True, connect_device=False)
        rt.link = DeviceLink(self.transport, geometry=rt.geometry, cmd_timeout=.3,
                             bounds=cfg["safety"]["pose_bounds"])
        rt.link.subscribe(rt._on_device_event)
        self.panel = rt.panel = PanelRuntime(rt, cfg)
        self.addCleanup(self.panel.stop)
        self.panel.cache.refresh_once()
        self.client = TestClient(self.panel.app, base_url="http://127.0.0.1:8081")
        self.headers = {"X-Panel-Token": self.panel.token}

    def test_manual_readback_reissue_and_viewer_agree(self):
        config = self.client.get("/viewer/api/config", headers=self.headers).json()
        self.assertEqual((config["h"], config["outlet_offset_cm"]), (21.91, 1.92))
        self.assertEqual(config["outlet_length_cm"], 2.27)
        self.assertEqual(config["outlet_pitch_deg"], -25.32)
        self.assertEqual(config["outlet_right_cm"], 3)
        self.assertEqual(config["shade"]["radius_cm"], 14)
        self.assertEqual(config["shade"]["base_height_cm"], 25.5)
        self.assertEqual(config["shade"]["riser"], dict(
            length_cm=26, width_cm=16.5, height_cm=15.5, center_offset_cm=5, yaw_deg=180))
        tip = dict(x=18, y=-3, z=33, pitch=-50)
        for path in ("/api/pose", "/api/pose", "/viewer/api/move"):
            res = self.client.post(path, json=tip, headers=self.headers)
            self.assertEqual(res.status_code, 200, res.text)
            sent = [c for c in self.transport.commands if c.startswith("pose ")][-1]
            self.assertEqual(sent.split()[1:5], ["31.2", "0.0", "4.2", "-24.7"])
            self.panel.cache.refresh_once()
            tip = self.panel.state()["device"]["pose"]
            self.assertEqual(tip, dict(x=18, y=-3, z=33, pitch=-50))
            self.assertEqual(self.panel.state()["device"]["shade_lowest_z_cm"], 11.7)
        self.panel.link._emit(Event("arm.arrived", ["31.2", "0.0", "4.2", "-24.7"]))
        self.assertEqual(self.panel.rt.ctx.state.arm, tip)
        self.assertIn("x=18.0, y=-3.0, z=33.0", self.panel.hub.recent()[-1]["text"])

    def test_side_point_and_guarded_bounds_match_both_panels(self):
        limits = self.client.get("/api/state", headers=self.headers).json()["limits"]
        self.assertEqual(limits["pitch"], [-90,90])
        self.assertEqual(limits["x"], [-3,22.6])
        self.assertEqual(limits["y"], [-22.6,22.6])
        self.assertEqual(limits["z"], [16,47.1])
        self.assertEqual(self.client.get("/viewer/api/limits", headers=self.headers).json()["bounds"],
                         limits)
        for path in ("/api/pose", "/viewer/api/move"):
            res = self.client.post(path, json=dict(x=-3,y=-18,z=33,pitch=-50), headers=self.headers)
            self.assertEqual(res.status_code, 200, res.text)

    def test_high_manual_pose_and_static_preview(self):
        target = dict(x=11.3, y=-3.0, pitch=14.7)
        self.transport.arm.set_joints(0, 75, -35, 0)
        self.transport.commands.clear()
        res = self.client.get("/api/pose/heights", params=target, headers=self.headers)
        self.assertEqual(res.json()["intervals"], [[37.2, 44.0]])
        self.assertEqual(self.transport.commands, [])
        for path in ("/api/pose", "/viewer/api/move"):
            self.transport.commands.clear()
            rejected = self.client.post(path, json=dict(target, z=30), headers=self.headers)
            self.assertEqual(rejected.status_code, 400)
            for detail in ("ELBOW_LIMIT", "-118.8°", "91.1°"):
                self.assertIn(detail, rejected.text)
            self.assertFalse(any(c.startswith("pose ") for c in self.transport.commands))
            res = self.client.post(path, json=dict(target, z=41.1), headers=self.headers)
            self.assertEqual(res.status_code, 200, res.text)
            self.assertIn("diag", self.transport.commands)
            sent = [c for c in self.transport.commands if c.startswith("pose ")]
            self.assertEqual(sent, ["pose 23.1 0.0 28.1 40.0 1500"])

    def test_high_manual_requires_real_path_and_is_not_a_preset(self):
        target = dict(x=11.3, y=-3, z=43.1, pitch=14.7)
        self.transport.arm.set_joints(0, 75, -35, 0)
        self.transport.arm.encoder["wrist"] = None
        for path in ("/api/pose", "/viewer/api/move"):
            res = self.client.post(path, json=target, headers=self.headers)
            self.assertEqual(res.status_code, 400, res.text)
            self.assertIn("关节回读", res.text)
        with self.assertRaises(ValueError):
            validate_preset(dict(name="high", steps=[target]), geometry=self.panel.geometry)
        self.assertFalse(any(c.startswith("pose ") for c in self.transport.commands))

    def test_radial_endpoint_rejects_inactive_and_invalid_request(self):
        for step, status in ((1,200), (2,422), (True,422)):
            res = self.client.post("/api/tracking/radial", headers=self.headers,
                                   json=dict(object_id="abc", step_cm=step))
            self.assertEqual(res.status_code, status)
            self.assertFalse(res.json().get("ok"))
        self.assertFalse(any(c.startswith("pose ") for c in self.transport.commands))

    def test_manual_endpoints_reject_high_readback_and_unsafe_pose(self):
        for path in ("/api/pose", "/viewer/api/move"):
            for tip in (dict(x=16, y=-3, z=56.9, pitch=45),
                        dict(x=26.6, y=-10.2, z=22.9, pitch=-39.8),
                        dict(x=13, y=-3, z=34, pitch=-30)):
                with self.subTest(path=path, tip=tip):
                    res = self.client.post(path, json=tip, headers=self.headers)
                    self.assertEqual(res.status_code, 400, res.text)
                    self.assertFalse(any(c.startswith("pose ") for c in self.transport.commands))

    def test_old_reachable_pose_now_outside_wrist_limit(self):
        res = self.client.post("/api/pose", headers=self.headers,
                               json=dict(x=13, y=-3, z=34, pitch=-30))
        self.assertEqual(res.status_code, 400, res.text)
        self.assertFalse(any(c.startswith("pose ") for c in self.transport.commands))
