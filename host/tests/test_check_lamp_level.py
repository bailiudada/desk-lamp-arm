"""静止测光轴前的检查。所有状态、事件和关节回读均来自内存主控。"""
from dataclasses import replace
import math
import unittest
from unittest.mock import patch

from lamp_host.config import settings
from lamp_host.link.device_link import DeviceLink
from lamp_host.world import ArmGeometry
from tests.fake_device import MemoryTransport
from tools.arm_viewer.kinematics import JointAngles, forward
from tools.check_lamp_geometry import (beam_floor_x, beam_from_boards, fit_assumed_level,
                                       light_pose, predict)
from tools.check_lamp_level import LEVEL, main, models, run_check


JOINT = "joint 0.0 90.0 -45.0 -23.5 5000"
REJECTED = (ValueError, RuntimeError, TimeoutError)


class LevelTransport(MemoryTransport):
    def __init__(self):
        super().__init__()
        self.arm.net = "sta 192.168.43.40:8266 clients=1"
        self.second_encoder = {}
        self.final_encoder = {}
        self.second_net = None
        self.arrival = True

    def send_line(self, line):
        if line == "status" and self.commands.count("status") == 1 and self.second_net:
            self.arm.net = self.second_net
        if line == "diag" and self.commands.count("diag") == 1:
            self.arm.encoder.update(self.second_encoder)
        super().send_line(line)
        if line.startswith("joint "):
            self.arm.encoder.update(self.final_encoder)
            if self.arrival:
                self._send("EVT arm.arrived 0 0 0 0")


class LampLevelTests(unittest.TestCase):
    def setUp(self):
        cfg = settings.load(settings.DEFAULT_PATH.with_name("settings.hotspot.yaml"))
        self.geometry = ArmGeometry.from_config(cfg)
        self.wire = LevelTransport()
        self.link = DeviceLink(self.wire, geometry=self.geometry)
        sleep = patch("tools.check_lamp_level.time.sleep")
        sleep.start()
        self.addCleanup(sleep.stop)

    def assert_read_only(self):
        self.assertTrue(all(line in ("status", "diag") for line in self.wire.commands),
                        self.wire.commands)

    def assert_rejected_before_move(self):
        with self.assertRaises(REJECTED):
            run_check(self.link, move=True)
        self.assert_read_only()

    def assert_moved_once(self):
        commands = self.wire.commands
        self.assertEqual([c for c in commands if c not in ("status", "diag", "stop")], [JOINT])
        before = commands[:commands.index(JOINT)]
        self.assertEqual(before.count("status"), 2)
        self.assertEqual(before.count("diag"), 2)

    def test_default_takes_two_samples_without_moving(self):
        run_check(self.link)
        self.assert_read_only()
        self.assertEqual(self.wire.commands.count("status"), 2)
        self.assertEqual(self.wire.commands.count("diag"), 2)

    def test_two_boards_recover_ray_independent_of_axial_length(self):
        j = JointAngles(12, 89, -45.6, -23.5)
        shot = JointAngles(1.9, 105.4, -66, -86.6)
        for length in (3.4, 17.7):
            g = replace(self.geometry, outlet_length_cm=length,
                        outlet_pitch_deg=-8.5, offset_cm=2.9)
            x, _, z, a = light_pose(g, j)
            slope = math.tan(math.radians(a))/math.cos(math.radians(j.base))
            p, q = [(u, z+(u-x)*slope) for u in (42, 79)]
            angle, d = beam_from_boards(self.geometry, j, p, q)
            self.assertAlmostEqual(angle, -8.5)
            self.assertAlmostEqual(d, 2.9)
            self.assertAlmostEqual(beam_floor_x(self.geometry, shot, angle, d),
                                   predict(g, [shot])[0][0])
            self.assertIsNone(beam_floor_x(self.geometry, j, angle, d))

    def test_invalid_board_measurements_are_rejected(self):
        for far in ((45, 40), (44, 40), (85, -1), (85, math.nan)):
            with self.assertRaises(ValueError):
                beam_from_boards(self.geometry, JointAngles(), (45, 40), far)

    def test_assumed_level_recovers_rigid_geometry_with_yaw(self):
        start = JointAngles(19, 89, -45, -2)
        end = JointAngles(18, 89, -45.6, -23.5)
        model = replace(self.geometry, outlet_length_cm=3.3, offset_cm=2.9,
                        outlet_pitch_deg=-forward(end).pitch)
        x, _, z, _ = light_pose(model, start)
        trial, d0, d1 = fit_assumed_level(self.geometry, start, (x, z), end,
                                          light_pose(model, end)[2])
        self.assertAlmostEqual(d0, d1)
        self.assertAlmostEqual(trial.offset_cm, 2.9)
        self.assertAlmostEqual(trial.light_length, 3.3)

    def test_level_estimate_exposes_mismatch_and_does_not_change_controls(self):
        start = JointAngles(.5, 89, -45.4, -2.2)
        end = JointAngles(.7, 89, -45.6, -23.5)
        trial, d0, d1 = fit_assumed_level(self.geometry, start, (8, 46), end, 43)
        self.assertAlmostEqual(d0-d1, 2.16, places=2)
        self.assertAlmostEqual(trial.outlet_pitch_deg, -19.9)
        self.assertAlmostEqual(light_pose(trial, end)[0], 9.64, places=2)
        self.assertEqual(self.geometry.outlet_pitch_deg, -25.32)
        old = JointAngles(1, 109.7, -71.3, -86.4)
        self.assertEqual(predict(trial, [old])[1], 1)
        example = replace(LEVEL, base=3.8, shoulder=60, elbow=-66.8)
        for m in (*models(self.geometry), trial, replace(trial, offset_cm=d0),
                  replace(trial, offset_cm=d1)):
            self.assertTrue(m.shade.destination_clear(example, m))
            for initial in (LEVEL, end):
                self.assertTrue(m.shade.safe_path(initial, example, m))
        self.assertAlmostEqual(predict(trial, [example])[0][0], 45, delta=.1)

    def test_offline_recording_cannot_open_a_connection(self):
        with patch("sys.argv", ["check", "--compare-recording", "unused"]), \
                patch("tools.check_lamp_level.read_joints", return_value=[JointAngles()]), \
                patch("tools.check_lamp_level.ReconnectingTcpTransport") as transport:
            main()
            transport.assert_not_called()

    def test_single_wrist_move_requires_arrival_and_post_move_readback(self):
        events = []
        self.link.subscribe(lambda event: events.append(event.name))
        run_check(self.link, move=True)
        self.assert_moved_once()
        self.assertEqual(events, ["arm.arrived"])
        after = self.wire.commands[self.wire.commands.index(JOINT) + 1:]
        self.assertEqual(after.count("diag"), 2)
        self.assertNotIn("stop", self.wire.commands)

    def test_manual_mode_allows_stable_encoder_at_tolerance_boundary(self):
        self.wire.arm.mode = "manual"
        self.wire.arm.encoder["base"] = 2.5
        self.wire.second_encoder["base"] = 3.0
        self.wire.final_encoder["base"] = 0.0
        run_check(self.link, move=True)
        self.assert_moved_once()

    def test_rejects_non_home_even_when_encoder_agrees(self):
        self.wire.arm.set_joints(0, 90, -45, -12)
        self.assert_rejected_before_move()

    def test_rejects_busy_arm(self):
        self.wire.arm.busy = True
        self.assert_rejected_before_move()

    def test_rejects_active_action_even_if_arm_reports_idle(self):
        self.wire.arm.action = "breathe"
        self.assert_rejected_before_move()

    def test_rejects_follow_mode(self):
        self.wire.arm.mode = "follow"
        self.assert_rejected_before_move()

    def test_rejects_missing_encoder(self):
        self.wire.arm.encoder["elbow"] = None
        self.assert_rejected_before_move()

    def test_rejects_excess_encoder_error(self):
        self.wire.arm.encoder["shoulder"] = 93.1
        self.assert_rejected_before_move()

    def test_rejects_drift_between_two_individually_valid_samples(self):
        self.wire.second_encoder["wrist"] = 0.6
        self.assert_rejected_before_move()

    def test_rejects_multiple_clients(self):
        for count in (2, 10):
            with self.subTest(count=count):
                self.wire.arm.net = f"sta 192.168.43.40:8266 clients={count}"
                self.assert_rejected_before_move()

    def test_rejects_another_client_joining_between_samples(self):
        self.wire.second_net = "sta 192.168.43.40:8266 clients=2"
        self.assert_rejected_before_move()

    def test_rejects_wrong_link_length(self):
        self.wire.arm.l4 = 17.5
        self.assert_rejected_before_move()

    def test_rejects_missing_shade_guard(self):
        self.link = DeviceLink(self.wire, geometry=replace(self.geometry, shade=None))
        self.assert_rejected_before_move()

    def test_rejects_path_blocked_only_in_alternative_geometry(self):
        with patch.object(type(self.geometry.shade), "safe_path",
                          lambda guard, start, end, model: model is self.geometry):
            self.assert_rejected_before_move()

    def test_idle_and_ack_without_arrival_are_insufficient(self):
        self.wire.arrival = False
        # 检查开始前的旧到位事件不能代替本次到位确认。
        self.wire.lines.append("EVT arm.arrived 0 0 0 0")
        with self.assertRaises(REJECTED):
            run_check(self.link, move=True)
        self.assert_moved_once()
        self.assertEqual(self.wire.commands.count("stop"), 1)

    def test_inaccurate_final_encoder_does_not_retry(self):
        self.wire.final_encoder["wrist"] = -19.5
        with self.assertRaises(REJECTED):
            run_check(self.link, move=True)
        self.assert_moved_once()
        self.assertIn("diag", self.wire.commands[self.wire.commands.index(JOINT) + 1:])
