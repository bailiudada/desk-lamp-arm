"""光斑微调测试，使用内存主控和模拟结构化云端响应。"""
import json
import math
import time
import unittest
from unittest.mock import Mock, patch

from lamp_host.aim import plan_pose, spot_on_plane
from lamp_host.brain.agent import Decision, compile_calls
from lamp_host.link.device_link import DeviceLink
from tests.fake_device import MemoryTransport
from lamp_host.runtime import Runtime


def move(direction, cm):
    return dict(tool="nudge_spot",direction=direction,distance_cm=cm)


class TestSpot(unittest.TestCase):
    def setUp(self):
        self.rt = Runtime({}, False, False, False)
        self.post = self.rt.brain.primary._post = Mock()
        self.wire = MemoryTransport()
        self.arm = self.wire.arm
        self.arm.set_pose(22,0,1,-45)
        self.rt.link = DeviceLink(self.wire, desk_height_cm=12,cmd_timeout=.3)
        self.rt.refresh_vision = Mock()
        self.item = dict(id="session-1",name="书",x=35,y=0,z=2,valid=True,stable=True,
                         status="stable",age_s=0,coord_age_s=0)
        self.tr = self.rt.tracking

    def spot(self,z=0):
        a = self.arm
        return spot_on_plane((a.x,a.y,a.z+12,a.pitch),z)

    def say(self, text, *calls):
        decision = dict(speech="好，我试一下。",actions=list(calls),feedback="none")
        self.post.return_value={"choices":[{"message":{"content":json.dumps(decision)}}]}
        plan = self.rt.on_utterance(text,source="voice")
        self.assertEqual(len(plan.calls),len(calls),self.rt.brain.trace)
        return plan._records[-1]

    def follow(self):
        self.rt.ctx.set_objects([self.item])
        rec = self.say("照书",dict(tool="point_at",object_id="session-1"))
        self.assertTrue(rec.ok,rec.detail)

    def tick(self,item):
        def detections(path,frame):
            frame.update(ts=time.time())
            return [item]
        with patch("lamp_host.tracking.read_detections",side_effect=detections):
            self.tr.target.next_check = 0
            self.tr.tick()

    def test_illumination_prefers_a_higher_pose_when_it_can_hit(self):
        target = (29.9, -38.4, 7.3)
        aim = plan_pose(*target, -40, height=12, bounds={})
        self.assertGreaterEqual(aim.pose[2], 24.0)
        self.assertLessEqual(aim.miss, 0.2)
        self.assertLess(math.dist(spot_on_plane(aim.pose, target[2]), target), 0.2)

    def test_illumination_can_aim_above_the_lamp(self):
        target = (38.0, 12.0, 42.0)
        aim = plan_pose(*target, -40, height=12, bounds={})
        self.assertGreater(aim.pose[3], 0.0)
        self.assertLessEqual(aim.pose[3], 45.0)
        self.assertLess(math.dist(spot_on_plane(aim.pose, target[2]), target), 0.2)

    def test_four_directions_compose_from_actual_light_spot(self):
        self.assertEqual(self.spot(),(35,0,0))
        for text, action, expected in [
                ("往左照一点",move("left",3),(35,3,0)),
                ("再右一点点",move("right",1),(35,2,0)),
                ("向前十厘米",move("forward",10),(45,2,0)),
                ("往后两厘米",move("backward",2),(43,2,0))]:
            rec = self.say(text,action)
            self.assertTrue(rec.ok,rec.detail)
            self.assertLess(math.dist(self.spot(),expected),.3)
        self.assertEqual(sum(s.startswith("pose ") for s in self.wire.commands),4)
        self.assertFalse(any(s.startswith(("action ","light ","servo ")) for s in self.wire.commands))
        self.assertIn("nudge_spot",self.post.call_args.args[0]["messages"][0]["content"])

    def test_tracking_offset_survives_motion_and_reacquisition(self):
        self.follow()
        self.assertTrue(self.say("左一点",move("left",3)).ok)
        self.assertTrue(self.say("再左一点点",move("left",1)).ok)
        self.assertEqual(self.tr.snapshot()["offset_cm"],[0,4])
        self.tick(dict(self.item,status="missing"))
        other = dict(self.item,x=39,y=-2)
        for _ in range(3):
            self.tick(other)
        self.assertEqual(self.tr.target.xyz,(39,-2,2))
        self.assertLess(math.dist(self.spot(2),(39,2,2)),.2)
        self.assertTrue(self.say("光斑回到书中心",dict(tool="center_spot")).ok)
        self.assertLess(math.dist(self.spot(2),(39,-2,2)),.2)
        self.assertEqual(self.tr.snapshot()["offset_cm"],[0,0])

    def test_new_target_clears_offset(self):
        self.follow()
        self.say("往右三厘米",move("right",3))
        self.item=dict(self.item,id="session-2",x=38)
        self.rt.ctx.set_objects([self.item])
        self.say("换一本",dict(tool="point_at",object_id="session-2"))
        self.assertEqual(self.tr.snapshot()["offset_cm"],[0,0])

    def test_no_downward_intersection(self):
        self.arm.set_pose(23,0,17,40)
        rec=self.say("向左一点",move("left",3))
        self.assertTrue(rec.ok)
        self.assertIn("正下方",rec.detail)
        self.assertLess(math.dist(self.spot(),(23,3,0)),.2)

    def test_unreachable_closest(self):
        rec=self.say("向后挪",move("backward",20))
        self.assertTrue(rec.ok)
        rec=self.say("再往后挪",move("backward",5))
        self.assertTrue(rec.ok)
        self.assertIn("无法精确照准",rec.detail)
        self.assertTrue(10<self.spot()[0]<15)
        self.assertFalse(self.say("再往后",move("backward",5)).ok)

    def test_no_sideways_swing_across_base(self):
        self.arm.set_pose(12,0,-2,-73.3)
        rec=self.say("向后挪二十厘米",move("backward",20))
        self.assertTrue(rec.ok,rec.detail)
        self.assertLess(abs(self.spot()[1]),.2)
        self.assertTrue(12 < self.spot()[0] < 15)

    def test_failed_pose_and_stale_plan(self):
        self.follow()
        generation=self.tr.generation
        with patch.object(self.rt.link,"pose",side_effect=ConnectionError("lost")):
            self.assertFalse(self.say("左移",move("left",3)).ok)
        self.assertEqual(self.tr.target.offset,(0,0))
        self.wire.commands.clear()
        self.tr.stop()
        ok,_=self.rt._dispatch("arm.nudge_spot",dict(direction="left",distance_cm=3,
                                                     _generation=generation))
        self.assertFalse(ok)
        self.assertFalse(self.wire.commands)

    def test_strict_schema(self):
        for bad in [move("left",True),move("up",3),move("right",-2),move("left",21),
                    move("forward","3"),move("backward",float("nan")),dict(move("left",3),x=1)]:
            with self.assertRaises(ValueError):
                Decision.model_validate(dict(speech="好",actions=[bad],feedback="none"))
        d=Decision.model_validate(dict(speech="好",actions=[move("left",3)],feedback="none"))
        with self.assertRaises(ValueError):
            compile_calls(d,{}, {},[],True)
