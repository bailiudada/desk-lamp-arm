"""从近水平姿态复核桌面照射，仅使用内存主控。"""
import unittest
from dataclasses import replace
import math
from unittest.mock import patch

from lamp_host.config import settings
from lamp_host.link.device_link import DeviceLink
from lamp_host.world import ArmGeometry
from tests.test_check_lamp_level import LevelTransport, REJECTED
from tools.arm_viewer.kinematics import JointAngles
from tools.check_lamp_geometry import beam_floor_x, light_pose, mount_from_floor_x, outlet_and_spot
from tools.check_lamp_level import DESK, _read_endpoint, main, run_desk_check


LEVEL_ANGLES = (0.0, 90.0, -45.0, -23.5)
DESK_COMMAND = "joint 3.8 60.0 -59.0 -23.5 8000"


class DeskCheckTests(unittest.TestCase):
    def setUp(self):
        cfg = settings.load(settings.DEFAULT_PATH.with_name("settings.hotspot.yaml"))
        self.geometry = ArmGeometry.from_config(cfg)
        self.wire = LevelTransport()
        self.wire.arm.set_joints(*LEVEL_ANGLES)
        self.link = DeviceLink(self.wire, geometry=self.geometry)
        sleep = patch("tools.check_lamp_level.time.sleep")
        sleep.start()
        self.addCleanup(sleep.stop)

    def assert_rejected_before_motion(self):
        with self.assertRaises(REJECTED):
            run_desk_check(self.link, move=True)
        self.assertTrue(all(c in ("status", "diag") for c in self.wire.commands),
                        self.wire.commands)

    def assert_single_motion(self):
        commands = self.wire.commands
        self.assertEqual([c for c in commands if c not in ("status", "diag", "stop")],
                         [DESK_COMMAND])
        before = commands[:commands.index(DESK_COMMAND)]
        self.assertCountEqual(before, ["status", "diag"] * 2)

    def test_default_only_checks_status_and_encoders(self):
        run_desk_check(self.link)
        self.assertCountEqual(self.wire.commands, ["status", "diag"] * 2)

    def test_moves_once_keeps_wrist_and_verifies_arrival_twice(self):
        events = []
        self.link.subscribe(lambda event: events.append(event.name))
        run_desk_check(self.link, move=True)
        self.assert_single_motion()
        self.assertEqual(self.wire.arm.joints["wrist"], LEVEL_ANGLES[3])
        self.assertEqual(events, ["arm.arrived"])
        after = self.wire.commands[self.wire.commands.index(DESK_COMMAND) + 1:]
        self.assertEqual(after.count("diag"), 2)
        self.assertNotIn("stop", self.wire.commands)

    def test_rejects_home_and_small_command_errors_without_repositioning(self):
        for joints in ((0, 90, -45, 0), (0, 90, -45, -23.4), (0, 89.9, -45, -23.5)):
            with self.subTest(joints=joints):
                self.wire.arm.set_joints(*joints)
                self.assert_rejected_before_motion()

    def test_rejects_drift_between_readbacks(self):
        self.wire.second_encoder["shoulder"] = 89.4
        self.assert_rejected_before_motion()

    def test_rejects_second_client_even_after_first_sample(self):
        self.wire.second_net = "sta 192.168.43.40:8266 clients=2"
        self.assert_rejected_before_motion()

    def test_rejects_path_from_measured_start_only_in_candidate_geometry(self):
        self.wire.arm.encoder["base"] = 0.7

        def safe_path(guard, start, end, model):
            return model is self.geometry or start.base == 0

        with patch.object(type(self.geometry.shade), "safe_path", safe_path):
            self.assert_rejected_before_motion()

    def test_read_only_check_also_rejects_a_blocked_desk_variant(self):
        def safe_path(guard, start, end, model):
            # 仅桌面校验额外采样的短支架情况受阻。
            return model.outlet_length_cm != 1.3

        with patch.object(type(self.geometry.shade), "safe_path", safe_path):
            with self.assertRaises(REJECTED):
                run_desk_check(self.link)
        self.assertCountEqual(self.wire.commands, ["status", "diag"] * 2)

    def test_rejects_unsafe_candidate_endpoint(self):
        with patch.object(type(self.geometry.shade), "destination_clear",
                          lambda guard, end, model: model is self.geometry):
            self.assert_rejected_before_motion()

    def test_rejects_only_if_three_pitch_axes_all_sag(self):
        def has_clearance(guard, end, model):
            return (end.shoulder, end.elbow, end.wrist) != (55, -64, -28.5)
        with patch.object(type(self.geometry.shade), "destination_clear", has_clearance):
            self.assert_rejected_before_motion()

    def test_stale_arrival_and_current_ack_cannot_replace_new_arrival(self):
        self.wire.lines.append("EVT arm.arrived 0 0 0 0")
        self.wire.arrival = False
        with self.assertRaises(REJECTED):
            run_desk_check(self.link, move=True)
        self.assert_single_motion()
        self.assertEqual(self.wire.commands.count("stop"), 1)

    def test_missing_final_encoder_does_not_repeat_motion(self):
        self.wire.final_encoder["elbow"] = None
        with self.assertRaises(REJECTED):
            run_desk_check(self.link, move=True)
        self.assert_single_motion()
        self.assertIn("diag", self.wire.commands[self.wire.commands.index(DESK_COMMAND) + 1:])

    def test_second_invocation_does_not_move_or_reset(self):
        run_desk_check(self.link, move=True)
        with self.assertRaises(REJECTED):
            run_desk_check(self.link, move=True)
        self.assert_single_motion()
        self.assertNotIn("stop", self.wire.commands)

    def test_readback_handles_settling_without_a_second_motion(self):
        self.wire.arm.set_joints(*DESK.as_list())
        self.wire.arm.encoder.update(base=2.4)
        self.wire.second_encoder["base"] = 3.1
        actual = _read_endpoint(self.link, DESK)
        self.assertEqual(actual.base, 3.1)
        self.assertEqual(self.wire.commands, ["status", "diag"] * 4)

    def test_unsettled_endpoint_stops_reading_after_six_samples(self):
        self.wire.arm.set_joints(*DESK.as_list())
        send = self.wire.send_line
        def jitter(line):
            self.wire.arm.encoder["base"] = 3 + self.wire.commands.count("diag") % 2
            send(line)
        self.wire.send_line = jitter
        with self.assertRaisesRegex(ValueError, "不稳定"):
            _read_endpoint(self.link, DESK)
        self.assertEqual(self.wire.commands, ["status", "diag"] * 6)

    def test_desk_projection_recovers_pitch_for_multiple_yaws_and_normal_offsets(self):
        g = replace(self.geometry, outlet_length_cm=3)
        for base, offset in ((-34, -2), (0, 0), (3.4, 2.74), (54, 3.82)):
            j = replace(DESK, base=base)
            x = beam_floor_x(g, j, -19.9, offset)
            self.assertAlmostEqual(mount_from_floor_x(g, j, x, offset), -19.9)
        observed = JointAngles(3.4, 58.3, -60, -23.8)
        mount = mount_from_floor_x(g, observed, 45.5, 2.737)
        self.assertAlmostEqual(mount, -25.06, places=2)

    def test_floor_observation_requires_a_valid_forward_ray(self):
        for j, x, d in ((replace(DESK, base=90), 45, 2), (DESK, math.nan, 2),
                        (DESK, -10, 2), (DESK, 45, 500)):
            with self.assertRaises(ValueError):
                mount_from_floor_x(self.geometry, j, x, d)

    def test_floor_fit_is_offline(self):
        with patch("sys.argv", ["check", "--desk-spot-x", "45.5", "--encoders",
                                "3.4", "58.3", "-60", "-23.8", "--outlet", "18", "33"]), \
                patch("tools.check_lamp_level.ReconnectingTcpTransport") as transport:
            main()
        transport.assert_not_called()

    def test_outlet_and_spot_estimate_does_not_require_assumed_beam_offset(self):
        j = JointAngles(3.4, 58.3, -60, -23.8)
        pitch, mount, length, d = outlet_and_spot(self.geometry, j, (18, 33), 45.5)
        self.assertAlmostEqual(pitch, -50.14, places=2)
        self.assertAlmostEqual(mount, -24.64, places=2)
        self.assertAlmostEqual(length, 2.54, places=2)
        self.assertAlmostEqual(d, 2.41, places=2)
        for spot in (18, 17, math.nan):
            with self.assertRaises(ValueError):
                outlet_and_spot(self.geometry, j, (18, 33), spot)
        for base in (-45, 0, 60):
            pose = replace(j, base=base)
            g = replace(self.geometry, offset_cm=1.5, outlet_length_cm=3, outlet_pitch_deg=-19)
            x, _, z, _ = light_pose(g, pose)
            spot = beam_floor_x(g, pose, -19, 1.5)
            _, mount, length, d = outlet_and_spot(self.geometry, pose, (x, z), spot)
            self.assertAlmostEqual(mount, -19)
            self.assertAlmostEqual(length, 3)
            self.assertAlmostEqual(d, 1.5)
