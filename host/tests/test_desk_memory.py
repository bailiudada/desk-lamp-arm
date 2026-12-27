"""桌面记忆、状态文件及照射执行回归。全程不连接设备或云端。"""
import json
import tempfile
import time
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

from lamp_host.vision.memory import DeskMemory
from lamp_host.vision.statefile import read_detections
from lamp_host.runtime import Runtime
from lamp_host.brain.agent import objects


def row(x=25, name="鼠标", u=0, valid=True):
    return dict(name=name, box=[u, 0, u+50, 60], x=x, y=0, z=2, valid=valid,
                n_points=100, frame="desk", unit="cm", mode="depth")


class MemoryTests(unittest.TestCase):
    def setUp(self):
        self.pool = DeskMemory()
        self.folder = tempfile.TemporaryDirectory()
        self.addCleanup(self.folder.cleanup)
        self.path = Path(self.folder.name) / "scene.json"

    def seed(self, *rows):
        for i in range(3):
            result = self.pool.update(rows or [row()], .1*i, lambda b: 600)
        return result

    def publish(self, memory, now=None):
        self.path.write_text(json.dumps(dict(ts=now or time.time(), detections=[],
                                             memory=memory)), encoding="utf8")

    def test_first_seen_and_jitter(self):
        self.assertFalse(self.pool.update([row()], 0)[0]["valid"])
        self.assertFalse(self.pool.update([row()], .1)[0]["valid"])
        self.assertTrue(self.pool.update([row()], .2)[0]["valid"])
        self.assertEqual(self.pool.update([row(25.8)], .3)[0]["x"], 25)
        self.assertTrue(25 < self.pool.update([row(28)], .4)[0]["x"] < 28)

    def test_occlusion_recovers_after_tracker_would_expire(self):
        uid = self.seed()[0]["id"]
        for i in range(1, 40):
            item = self.pool.update([], .2+i*.1, lambda b: 400)[0]
            self.assertTrue(item["valid"])
        self.assertEqual(item["status"], "occluded")
        self.assertEqual(self.pool.update([row()], 4.2)[0]["id"], uid)

    def test_background_and_sparse_depth(self):
        self.seed()
        self.assertTrue(self.pool.update([row(valid=False)], .3)[0]["valid"])
        for i in range(3):
            result = self.pool.update([], .4+i*.1, lambda b: 800)
        self.assertFalse(result)

    def test_invalid_depth_does_not_extend_lifetime(self):
        self.seed()
        for i in range(1, 7):
            item = self.pool.update([row(valid=False)], i)[0]
        self.assertFalse(item["valid"])
        self.assertIsNone(item["x"])

    def test_ttl_and_disconnect(self):
        uid = self.seed(row(name="手机"), row(name="显示器"), row(name="手"), row(name="人"))
        self.assertEqual(len(uid), 2)
        for t in range(1, 5):
            items = self.pool.update([], t)
        self.assertEqual([o["name"] for o in items], ["显示器"])
        self.assertFalse(self.pool.update([], 7))
        self.assertNotEqual(self.pool.update([row(name="显示器")], 8)[0]["id"], uid[1]["id"])

    def test_jump_and_confirm(self):
        uid = self.seed()[0]["id"]
        self.assertFalse(self.pool.update([row(55)], .3)[0]["valid"])
        self.assertTrue(self.pool.update([row()], .4)[0]["valid"])
        for i in range(3):
            hit = self.pool.update([row(40, u=160)], .5+i*.1)[0]
            self.assertEqual(hit["valid"], i == 2)
        self.assertEqual((hit["id"], hit["x"]), (uid, 40))

    def test_same_class_reverse_order(self):
        a, b = row(), row(45, u=100)
        original = self.seed(a, b)
        self.pool.update([], .3)
        current = self.pool.update([b, a], .4)
        self.assertEqual([(t["id"], t["x"]) for t in original],
                         [(t["id"], t["x"]) for t in current])

    def test_file_delay_and_no_fake_detection(self):
        self.seed()
        self.pool.update([], 2)
        self.pool.update([], 4)
        self.publish(self.pool.update([], 5), 100)
        frame = {}
        self.assertTrue(read_detections(self.path, 100.1, frame=frame)[0]["valid"])
        self.assertEqual(frame["detections"], [])
        self.assertEqual(read_detections(self.path, 100.3), [])
        self.assertIsNone(read_detections(self.path, 103))

    def runtime(self):
        rt = Runtime({}, False, False, False)
        rt.vision_state = self.path
        rt.link = Mock(last_ok=True, motion_epoch=0)
        rt.link.servo_bus_alive.return_value = (True, "")
        return rt

    def test_cloud_delay_then_occlusion(self):
        rt = self.runtime()
        initial = self.seed()
        self.publish(initial)
        def respond(payload):
            item = json.loads(payload["messages"][1]["content"])["objects"][0]
            self.assertNotIn("x", item)
            self.publish(self.pool.update([], .6))
            decision = dict(speech="准备照射", feedback="none",
                            actions=[dict(tool="point_at", object_id=item["id"])])
            return {"choices": [{"message": {"content": json.dumps(decision)}}]}
        rt.brain.primary._post = respond
        result = rt.on_utterance("照鼠标")
        rt.link.pose.assert_called_once()
        self.assertIn("上次可信位置", result._records[0].detail)

    def test_wait_for_pending_and_reject_after_reset(self):
        rt = self.runtime()
        self.publish(self.pool.update([row()], 0))
        rt.refresh_vision()
        obj = objects(rt)[0]
        self.assertEqual(obj["aim_status"], "pending")
        args = dict(target="鼠标", object_id=obj["id"])
        with patch.object(rt._stop, "wait", side_effect=lambda _: self.publish(self.seed())):
            self.assertTrue(rt._dispatch("arm.point_at", args)[0])
        self.pool.reset()
        self.publish(self.seed())
        self.assertFalse(rt._dispatch("arm.point_at", args)[0])
        rt.link.pose.assert_called_once()

    def test_small_continuous_motion(self):
        self.seed()
        self.pool.update([row(27)], .3)
        self.assertEqual(self.pool.update([row(29)], .4)[0]["status"], "moving")
        for i in range(3):
            hit = self.pool.update([row(33)], .5 + i*.1)[0]
        self.assertEqual((hit["status"], hit["x"]), ("stable", 33))

    def test_invalidated_during_servo_check(self):
        rt = self.runtime()
        before = self.seed()[0]
        self.publish([before])
        rt.refresh_vision()
        def lost():
            self.publish([])
            return True, ""
        rt.link.servo_bus_alive.side_effect = lost
        result = rt._dispatch("arm.point_at", dict(target="鼠标", object_id=before["id"]))
        self.assertFalse(result[0])
        rt.link.pose.assert_not_called()
