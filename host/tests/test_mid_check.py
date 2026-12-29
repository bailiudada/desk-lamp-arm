"""从桌面验证姿态向中间腕角的单次校验，全程使用内存设备。"""
import unittest
from unittest.mock import patch

from lamp_host.config import settings
from lamp_host.link.device_link import DeviceLink
from lamp_host.world import ArmGeometry
from tests.test_check_lamp_level import LevelTransport, REJECTED
from tools.arm_viewer.kinematics import JointAngles
from tools.check_lamp_geometry import fit_two_desks, predict
from tools.check_lamp_level import _watch_mid, main, run_mid_check


MID_COMMAND = "joint 3.8 60.0 -30.0 -50.0 10000"


class MidCheckTests(unittest.TestCase):
    def setUp(self):
        cfg = settings.load(settings.DEFAULT_PATH.with_name("settings.hotspot.yaml"))
        self.geometry = ArmGeometry.from_config(cfg)
        self.wire = LevelTransport()
        self.wire.arm.set_joints(3.8, 60, -59, -23.5)
        self.link = DeviceLink(self.wire, geometry=self.geometry)
        sleep = patch("tools.check_lamp_level.time.sleep")
        sleep.start()
        self.addCleanup(sleep.stop)

    def assert_rejected_before_motion(self):
        with self.assertRaises(REJECTED):
            run_mid_check(self.link, move=True)
        self.assertTrue(all(c in ("status", "diag") for c in self.wire.commands),
                        self.wire.commands)

    def test_default_only_reads_two_samples(self):
        run_mid_check(self.link)
        self.assertEqual(self.wire.commands, ["status", "diag"] * 2)

    def test_offline_holdout_predictions_do_not_control_device(self):
        for x, expected in (("50.962", "1.000"), ("61.0468", "0.720")):
            with patch("sys.argv", ["check", "--mid-spot-x", x,
                                    "--encoders", "3.1", "58.3", "-32.2", "-49.2"]), \
                    patch("tools.check_lamp_level.ReconnectingTcpTransport") as transport, \
                    patch("builtins.print") as output:
                main()
                transport.assert_not_called()
                self.assertIn("比例约 " + expected, str(output.call_args_list))

    def test_spot_fit_rejects_motion_flags(self):
        with patch("sys.argv", ["check", "--mid-spot-x", "51", "--mid-once"]), \
                patch("tools.check_lamp_level.ReconnectingTcpTransport") as transport:
            with self.assertRaises(SystemExit):
                main()
            transport.assert_not_called()

    def test_two_desk_fit_matches_observed_bands_but_rejects_old_wrist_pose(self):
        a = JointAngles(3.4, 58.3, -60, -23.8)
        b = JointAngles(3.1, 58.3, -32.2, -49.2)
        data = [(a, (18, 33), 45.5), (b, (16, 37), 48)]
        trial = fit_two_desks(self.geometry, data)
        self.assertEqual(trial, fit_two_desks(self.geometry, data[::-1]))
        self.assertAlmostEqual(trial.outlet_pitch_deg, -25.32, places=2)
        self.assertAlmostEqual(trial.light_length, 2.27, places=2)
        (x, y), blocked = predict(trial, [a,b])
        self.assertEqual(blocked, 0)
        self.assertTrue(43 <= x <= 48 and 43 <= y <= 53)
        self.assertEqual(predict(trial, [JointAngles(1,109.7,-71.3,-86.4)])[1], 1)
        self.assertEqual(self.geometry.light_length, 2.27)

    def test_mid_comparison_includes_phone_replay_without_connection(self):
        with patch("sys.argv", ["check", "--mid-spot-x", "48", "--encoders",
                                "3.1", "58.3", "-32.2", "-49.2", "--outlet", "16", "37",
                                "--phone-log", "unused"]), \
                patch("tools.check_lamp_level.read_joints", return_value=[JointAngles(1,109.7,-71.3,-86.4)]), \
                patch("tools.check_lamp_level.ReconnectingTcpTransport") as transport:
            main()
            transport.assert_not_called()

    def test_feedback_during_motion_is_not_a_legal_start(self):
        self.wire.arm.busy = True
        with self.assertRaises(ValueError):
            self.link.illumination_start()
        soft, actual = self.link.motion_feedback()
        self.assertEqual(soft, actual)

    def test_monitor_handles_tracking_and_rejects_lag(self):
        # 真机 status 的 busy 表示动作库忙。直接 joint 时只有 arm=MOVING。
        status = self.wire.arm.status_text
        self.wire.arm.status_text = lambda: [s.replace("busy=yes", "busy=no") for s in status()]
        self.wire.arm.busy = True
        self.wire.arm.set_joints(3.8, 60, -44.5, -36.8)
        self.wire.arm.encoder.update(shoulder=58.3, elbow=-45.6, wrist=-37.2)
        with patch("tools.check_lamp_level.time.sleep",
                   side_effect=lambda _: setattr(self.wire.arm, "busy", False)):
            _watch_mid(self.link, [])
        self.assertIn("diag", self.wire.commands)
        self.wire.arm.busy = True
        self.wire.arm.encoder.update(elbow=-48, wrist=-39.8)
        with self.assertRaisesRegex(RuntimeError, "同步"):
            _watch_mid(self.link, [])

    def test_lag_stops_without_resubmitting(self):
        with patch("tools.check_lamp_level._watch_mid", side_effect=RuntimeError("同步异常")):
            with self.assertRaises(RuntimeError):
                run_mid_check(self.link, move=True)
        self.assertEqual([c for c in self.wire.commands if c not in ("status", "diag")],
                         [MID_COMMAND, "stop"])

    def test_moves_once_confirms_arrival_and_refuses_to_repeat(self):
        events = []
        self.link.subscribe(lambda ev: events.append(ev.name))
        run_mid_check(self.link, move=True)
        self.assertEqual(events, ["arm.arrived"])
        commands = self.wire.commands
        index = commands.index(MID_COMMAND)
        self.assertEqual(commands[:index], ["status", "diag"] * 2)
        self.assertEqual(commands[index + 1:].count("diag"), 2)
        with self.assertRaises(REJECTED):
            run_mid_check(self.link, move=True)
        self.assertEqual([c for c in commands if c not in ("status", "diag")], [MID_COMMAND])

    def test_rejects_wrong_origin_even_when_encoders_agree(self):
        for joints in ((0, 90, -45, -23.5), (3.8, 60, -66.8, -23.5),
                       (3.8, 60, -59, -23.4)):
            with self.subTest(joints=joints):
                self.wire.arm.set_joints(*joints)
                self.assert_rejected_before_motion()

    def test_rejects_second_client_during_checks(self):
        self.wire.second_net = "sta 192.168.43.40:8266 clients=2"
        self.assert_rejected_before_motion()

    def test_rejects_missing_encoder(self):
        self.wire.arm.encoder["wrist"] = None
        self.assert_rejected_before_motion()

    def test_rejects_inaccurate_encoder(self):
        self.wire.arm.encoder["elbow"] = -62.1
        self.assert_rejected_before_motion()

    def test_rejects_unstable_encoder(self):
        self.wire.second_encoder["shoulder"] = 59.4
        self.assert_rejected_before_motion()

    def test_rejects_unsafe_path_from_measured_start(self):
        self.wire.arm.encoder["base"] = 3.4
        with patch.object(type(self.geometry.shade), "safe_path",
                          lambda guard, start, end, model: start.base != 3.4):
            self.assert_rejected_before_motion()

    def test_missing_final_encoder_does_not_trigger_another_move(self):
        self.wire.final_encoder["elbow"] = None
        with self.assertRaises(REJECTED):
            run_mid_check(self.link, move=True)
        self.assertEqual([c for c in self.wire.commands if c not in ("status", "diag", "stop")],
                         [MID_COMMAND])
