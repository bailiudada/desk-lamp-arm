import unittest
from unittest.mock import Mock, patch

from lamp_host.aim import plan_pose
from lamp_host.behavior import _step
from lamp_host.config import settings
from lamp_host.link.device_link import DeviceLink
from lamp_host.world import ArmGeometry
from tools.arm_viewer.kinematics import JointAngles, WorldPose, inverse
from tools.arm_viewer.presets import validate_preset


class PresetRecovery(unittest.TestCase):
    def setUp(self):
        self.transport = Mock(connected=True)
        self.link = DeviceLink(self.transport, desk_height_cm=12, cmd_timeout=.3)
        self.link.wait_idle = Mock()
        self.rt = Mock(link=self.link, pose_bounds={}, geometry=self.link.geometry)
        self.step = dict(move_ms=800, hold_ms=0)
        self.request = (15.8, 18.3, 31.3, -7.2)

    def play(self, replies):
        self.transport.read_line.side_effect = replies
        with self.link.motion_sequence():
            return _step(self.rt, "custom.test", 1, 2, self.step, self.request)

    def test_closest_pitch_and_log(self):
        self.assertTrue(self.play(["pose ACCEPTED ik=OK", "OK pose"]))
        args = self.transport.send_line.call_args.args[0].split()
        self.assertEqual(args[1:4], ["15.8", "18.3", "19.3"])
        pitch = float(args[4])
        self.assertTrue(inverse(WorldPose(15.8,18.3,19.3,pitch)).ok)
        self.assertFalse(inverse(WorldPose(15.8,18.3,19.3,pitch-.1)).ok)
        log = str(self.rt.panel.hub.log.call_args_list)
        for s in ("落点 1/2", "自动调整", "OK pose", "耗时", "-7.2"):
            self.assertIn(s, log)

    def test_short_head_playback_matches_viewer_projection(self):
        cfg = settings.load(settings.DEFAULT_PATH.with_name("settings.hotspot.yaml"))
        geometry = ArmGeometry.from_config(cfg)
        bounds = cfg["safety"]["pose_bounds"]
        self.link = DeviceLink(self.transport, bounds=bounds, geometry=geometry)
        self.link.wait_idle = Mock()
        self.link.illumination_start = Mock(return_value=(JointAngles(), JointAngles()))
        self.rt = Mock(link=self.link, pose_bounds=bounds, geometry=geometry)
        keys = ("x", "y", "z", "pitch")
        preset = dict(name="test", steps=[dict(zip(keys, self.request)) | self.step])
        projected = validate_preset(preset, geometry=geometry, bounds=bounds,
                                    adjust=True, check_reach=True)["steps"][0]
        pose = tuple(projected[k] for k in keys)
        self.assertNotEqual(self.request, pose)
        self.assertTrue(self.play(["pose ACCEPTED ik=OK", "OK pose"]))
        self.transport.send_line.assert_called_once()
        cmd = self.transport.send_line.call_args.args[0].split()
        self.assertEqual(cmd[0], "pose")
        self.assertEqual(tuple(map(float, cmd[1:5])), geometry.wire_pose(pose))
        self.link.illumination_start.assert_called_once()

    def test_explicit_rejection_uses_different_legal_pose(self):
        self.play(["EVT fault 4 OUT_OF_REACH", "pose OUT_OF_REACH ik=OUT_OF_REACH",
                   "ERR pose", "pose ACCEPTED ik=OK", "OK pose"])
        a,b = self.transport.send_line.call_args_list
        self.assertNotEqual(a,b)
        self.assertTrue(inverse(WorldPose(*map(float,b.args[0].split()[1:5]))).ok)

    def test_partial_reply_is_not_replayed(self):
        self.transport.read_line.return_value = None
        self.transport.read_line.side_effect = None
        self.link.cmd_timeout = .02
        with self.assertRaisesRegex(RuntimeError, "等待确认超时"):
            _step(self.rt, "custom.test", 1, 2, self.step, self.request)
        self.transport.send_line.assert_called_once()
        self.link.wait_idle.assert_not_called()

    def test_delayed_ack_after_partial_reply(self):
        self.transport.read_line.side_effect = ["pose ACCEPTED ik=OK", None, "OK pose"]
        with patch("lamp_host.link.device_link.time.monotonic", side_effect=[0,.01,.18,.23,.25]):
            self.link.pose(23,0,25,0)
        self.assertTrue(self.link.last_ok)

    def test_abort_does_not_retry(self):
        with self.assertRaisesRegex(RuntimeError, "中断"):
            self.play(["EVT fault action nod ABORTED", "pose OUT_OF_REACH", "ERR pose"])
        self.transport.send_line.assert_called_once()

    def test_outside_workspace(self):
        out = plan_pose(100,60,65,-30, height=12, bounds={}, illuminate=False)
        x,y,z,p = out.pose
        self.assertTrue(inverse(WorldPose(x,y,round(z-12,1),p)).ok)
        self.assertGreater(out.miss,0)
