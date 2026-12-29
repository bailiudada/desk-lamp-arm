"""用真实协议解析、模拟硬件和视觉状态验证跟踪控制。"""
import json
import math
import tempfile
import time
import unittest
from pathlib import Path
from unittest.mock import patch

from lamp_host.runtime import Runtime
from lamp_host.link.device_link import DeviceLink
from lamp_host.tracking import focus_level
from lamp_host.vision.memory import DeskMemory
from lamp_host.brain.agent import Decision, compile_calls


class Wire:
    def __init__(self):
        self.sent = []
        self.pending = []
        self.busy = False
        self.on_status = None

    def send_line(self, line):
        self.sent.append(line)
        op = line.split()[0]
        if op == "status":
            if self.on_status:
                self.on_status()
            arm = "MOVING" if self.busy else "IDLE"
            self.pending.extend([f"arm={arm} pose_known=yes mode=idle", "action=- busy=no"])
        self.pending.append("OK "+op)

    def read_line(self, timeout):
        return self.pending.pop(0) if self.pending else None


class TrackingTests(unittest.TestCase):
    def setUp(self):
        self.rt = Runtime({}, False, False, False)
        self.wire = Wire()
        self.rt.link = DeviceLink(self.wire, desk_height_cm=12)
        self.folder = tempfile.TemporaryDirectory()
        self.addCleanup(self.folder.cleanup)
        self.rt.vision_state = Path(self.folder.name)/"state.json"
        self.tr = self.rt.tracking
        self.clock = time.time()-.4
        self.item = dict(name="鼠标", id="session-1", x=32, y=12, z=3, status="stable",
                         valid=True, stable=True, mode="depth", n_points=120, frame="desk",
                         unit="cm", age_s=0, coord_age_s=0, ttl_s=5, size_cm=10)
        self.publish([self.item])
        self.rt.refresh_vision()

    def publish(self, items, age=0):
        self.clock = max(self.clock+.001, time.time()-.1)
        self.rt.vision_state.write_text(json.dumps(dict(
            ts=self.clock-age, detections=[], memory=items)), encoding="utf8")

    def start(self):
        with self.rt.link.motion_sequence():
            ok, msg = self.rt._dispatch("arm.point_at", {"target":"鼠标", "object_id":"session-1"})
        self.assertTrue(ok,msg)
        self.assertTrue(self.tr.snapshot()["active"])
        self.assertIn("servo 2 800 1600", self.wire.sent)
        self.wire.sent.clear()

    def tick(self, *items, age=0):
        self.publish(items, age)
        self.tr.target.next_check = 0
        self.tr.tick()

    def test_size_and_distance(self):
        self.assertEqual([focus_level(dict(name="物品",size_cm=s),18)
                          for s in (8,18,40)], [800,400,0])
        self.assertEqual(focus_level(dict(name="杯子",size_cm=13),18,800),800)
        self.assertEqual(focus_level(dict(name="杯子",size_cm=13),10),0)

    def test_jitter_occlusion_and_recovery(self):
        self.start()
        self.tick(dict(self.item,x=32.8))
        self.tick(dict(self.item,x=24,status="missing"))
        self.tick(dict(self.item,x=24),age=1.4)
        self.tick()
        self.assertEqual(self.wire.sent, [])
        self.tick(dict(self.item,x=24))
        self.tick(dict(self.item,x=24))
        self.assertEqual(self.wire.sent, [])
        self.tick(dict(self.item,x=24))
        self.assertEqual(len([l for l in self.wire.sent if l.startswith("pose ")]),1)
        self.assertEqual(self.tr.target.xyz, (27,12,3))
        self.tick(dict(self.item,x=24))
        self.assertEqual(self.tr.target.xyz, (24,12,3))

    def test_reappearance_with_flashing_coordinates_does_not_move(self):
        self.start()
        self.tick()
        for x in (22, 38, 22, 38, 22):
            self.tick(dict(self.item, x=x))
        self.assertFalse(self.wire.sent)
        self.tick(dict(self.item, x=22))
        self.assertFalse(self.wire.sent)
        self.tick(dict(self.item, x=22))
        self.assertLessEqual(math.dist(self.tr.target.xyz, (32, 12, 3)), 5.0)
        self.assertEqual(sum(line.startswith("pose ") for line in self.wire.sent), 1)

    def test_moving_track_filters_spikes(self):
        mem = DeskMemory()
        for i,x in enumerate((32,32,32,35,38,41)):
            row = mem.update([dict(self.item,box=[0,0,60,60],x=x)],i*.1)[0]
        self.assertEqual(row["status"],"moving")
        self.assertEqual(row["motion_xyz"],(41,12,3))
        self.start()
        for _ in range(2):
            self.tick(dict(row,id="session-1"))
        self.assertFalse(self.wire.sent)
        self.tick(dict(row,id="session-1"))
        self.assertEqual(self.tr.target.xyz,(37,12,3))
        bad = mem.update([dict(self.item,box=[0,0,60,60],x=90)],.6)[0]
        self.assertIsNone(bad["motion_xyz"])

    def test_reacquire_same_session_only(self):
        self.start()
        for _ in range(4):
            self.tick(dict(self.item,id="newsession-2",y=6))
        self.assertFalse(self.wire.sent)
        for _ in range(3):
            self.tick(dict(self.item,id="session-2",y=5))
        self.assertEqual(self.tr.target.uid, "session-2")
        self.assertEqual(self.tr.target.xyz, (32,7,3))
        self.tick(dict(self.item,id="session-2",y=5))
        self.assertEqual(self.tr.target.xyz, (32,5,3))

    def test_ambiguous_targets_never_rebound(self):
        self.start()
        self.tick(self.item,dict(self.item,id="session-2",x=30))
        for _ in range(4):
            self.tick(dict(self.item,id="session-2",x=30))
        self.assertFalse(self.wire.sent)
        self.assertTrue(self.tr.snapshot()["active"])

    def test_small_follow_move_keeps_lamp_radius_and_height_when_possible(self):
        self.start()
        before = self.tr.target.pose
        self.tick(dict(self.item, y=14))
        after = self.tr.target.pose
        self.assertNotEqual(before[:2], after[:2])
        self.assertAlmostEqual(math.hypot(*before[:2]), math.hypot(*after[:2]), delta=.15)
        self.assertEqual(after[2], before[2])

    def test_busy_drops_old_frames(self):
        self.start()
        with self.rt.link.motion_sequence():
            self.tick(dict(self.item,x=26))
        self.wire.busy = True
        with patch("lamp_host.tracking.plan_spot") as plan:
            self.tick(dict(self.item,x=28))
            plan.assert_not_called()
        self.wire.busy = False
        self.tick(dict(self.item,x=28.5))
        self.assertEqual(self.tr.target.xyz,(28.5,12,3))
        self.assertEqual(sum(l.startswith("pose ") for l in self.wire.sent),1)

    def test_cancel_during_preflight(self):
        self.start()
        self.wire.on_status = self.tr.stop
        self.tick(dict(self.item,y=7))
        self.assertEqual(self.wire.sent, ["status"])
        self.assertFalse(self.tr.snapshot()["active"])

    def test_recheck_after_status_discards_target_lost_while_waiting(self):
        self.start()
        self.wire.on_status = lambda: self.publish([dict(self.item, status="missing")])
        self.tick(dict(self.item, x=28))
        self.assertEqual(self.wire.sent, ["status"])
        self.assertIsNone(self.tr.snapshot()["observed_xyz"])

    def test_recheck_after_status_tracks_latest_frame_not_old_one(self):
        self.start()
        self.wire.on_status = lambda: self.publish([dict(self.item, x=28)])
        self.tick(dict(self.item, x=30))
        self.assertEqual(self.tr.snapshot()["goal_xyz"], (28,12,3))
        self.assertEqual(len([s for s in self.wire.sent if s.startswith("pose ")]), 1)

    def test_same_id_moving_recovery_does_not_require_stop(self):
        self.start()
        self.tick()
        for x in (34,38,42):
            self.tick(dict(self.item, valid=False, stable=False, status="moving", motion_xyz=[x,12,3]))
        snap = self.tr.snapshot()
        self.assertEqual(snap["observed_xyz"], (42,12,3))
        self.assertEqual(snap["goal_xyz"], (37,12,3))
        self.assertEqual(snap["remaining_cm"], 5)

    def test_stop_tool_and_emergency(self):
        self.start()
        d=Decision.model_validate(dict(speech="好的",actions=[dict(tool="stop_tracking")],
                                       feedback="none"))
        call=compile_calls(d,{}, {},[])[0]
        self.assertTrue(self.rt._dispatch(call.name,call.args)[0])
        self.assertFalse(self.tr.snapshot()["active"])
        self.assertEqual(self.wire.sent, [])
        self.start()
        self.rt._dispatch("arm.stop",{})
        self.assertFalse(self.tr.snapshot()["active"])
        self.assertEqual(self.wire.sent,["stop"])

    def test_manual_focus_override(self):
        self.start()
        with patch("lamp_host.behavior.set_focus",return_value=(True,"已调节")):
            self.rt._dispatch("arm.focus", dict(value=0))
        self.tr.target.focus_after=0
        self.tick(dict(self.item,y=6))
        self.assertFalse(self.tr.target.auto)
        self.assertFalse(any(s.startswith("servo ") for s in self.wire.sent))

    def test_first_aim_already_moving(self):
        mem = DeskMemory()
        for i,x in enumerate((26,29,32)):
            row = mem.update([dict(self.item,box=[0,0,60,60],x=x)],i*.1)[0]
        self.assertEqual(row["motion_xyz"], (32,12,3))
        self.publish([dict(row,id="session-1")])
        self.start()
        self.assertEqual(self.tr.target.xyz,(32,12,3))

    def test_prevent_delayed_cloud_restart_after_stop(self):
        generation = self.tr.generation
        self.tr.stop()
        ok, _ = self.rt._dispatch("arm.point_at",dict(target="鼠标",object_id="session-1",
                                                      _generation=generation))
        self.assertFalse(ok)
        self.assertFalse(self.tr.snapshot()["active"])
        self.assertFalse(any(x.startswith("pose ") for x in self.wire.sent))

    def test_auto_focus_updates_without_repeating_movement(self):
        self.start()
        self.tr.target.focus_after = 0
        self.tick(dict(self.item,size_cm=40))
        self.assertIn("servo 2 0 1600", self.wire.sent)
        self.assertFalse(any(x.startswith("pose ") for x in self.wire.sent))
