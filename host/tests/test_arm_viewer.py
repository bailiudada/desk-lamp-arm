"""arm_viewer 的黄金用例：把 Python 镜像锁在固件 C++ 的行为上。

用例来源：esp32/test/test_core/test_main.cpp。若固件运动学改了而这里没改，
这些测试必须红——这是防止"工具说可达、固件说不可达"的唯一办法。
"""
import json
import math
import os
import tempfile
import threading
import time
import unittest
from pathlib import Path
from unittest.mock import patch, Mock

from tools.arm_viewer.bridge import (
    PreviewBridge, SharedBridge, DEFAULT_BOUNDS, FIRMWARE_JOINT_LIMITS, desk_height, limits_state,
    parse_arrived, parse_get, pose_bounds, simulated_state,
)
from tools.arm_viewer.presets import (
    PresetPlayer, list_presets, load_preset, preset_dir, save_preset, validate_preset,
)
from tools.arm_viewer.server import create_app
from tools.arm_viewer.kinematics import (
    L4_DEFAULT, JointAngles, WorldPose, forward, inverse, inverse_nearest_pitch,
    link4, set_link4, within_limits,
)


class TestKinematicsGolden(unittest.TestCase):
    def tearDown(self):
        set_link4(L4_DEFAULT)

    def test_fk_ik_roundtrip(self):
        # 与固件 test_fk_ik_roundtrip 同一组关节角
        cases = [
            (0.0, 45.0, -45.0, -30.0),
            (30.0, 60.0, -60.0, 0.0),
            (-20.0, 100.0, -20.0, -30.0),
            (45.0, 80.0, -70.0, 20.0),
        ]
        for base, shoulder, elbow, wrist in cases:
            joints = JointAngles(base, shoulder, elbow, wrist)
            pose = forward(joints)
            result = inverse(pose)
            self.assertEqual("OK", result.status, (joints, pose, result.status))
            for got, want in zip(result.joints.as_list(), joints.as_list()):
                self.assertAlmostEqual(want, got, delta=0.05)
            self.assertAlmostEqual(pose.pitch, result.achieved_pitch, delta=0.05)

    def test_pitch_is_accumulated(self):
        j = JointAngles(0.0, 90.0, -30.0, -60.0)
        self.assertAlmostEqual(0.0, forward(j).pitch, delta=0.01)
        j.wrist = -90.0
        self.assertAlmostEqual(-30.0, forward(j).pitch, delta=0.01)

    def test_out_of_reach(self):
        r = inverse(WorldPose(120.0, 0.0, 10.0, -30.0))
        self.assertEqual("OUT_OF_REACH", r.status)

    def test_degenerate_target_rejected(self):
        r = inverse(WorldPose(1.0, 0.0, 3.0, -30.0))
        self.assertNotEqual("OK", r.status)

    def test_invalid_input(self):
        r = inverse(WorldPose(float("nan"), 0.0, 10.0, -30.0))
        self.assertEqual("INVALID_INPUT", r.status)

    def test_link4_rejects_garbage(self):
        set_link4(L4_DEFAULT)
        set_link4(-5.0)
        self.assertAlmostEqual(L4_DEFAULT, link4(), delta=1e-3)
        set_link4(500.0)
        self.assertAlmostEqual(L4_DEFAULT, link4(), delta=1e-3)

    def test_current_firmware_pose_roundtrip(self):
        # 2026-12-14 实机 get 回读：pose=(15,0,3) pitch=-49
        joints = JointAngles(0.0, 115.7, -88.5, -76.2)
        pose = forward(joints)
        self.assertAlmostEqual(15.0, pose.x, delta=0.15)
        self.assertAlmostEqual(0.0, pose.y, delta=0.15)
        self.assertAlmostEqual(3.0, pose.z, delta=0.15)
        self.assertAlmostEqual(-49.0, pose.pitch, delta=0.15)

    def test_pose_command_pitch_fallback(self):
        # D(15,0,15) -> W(15,0,3)：请求 -30，固件实际退让到 -49
        r = inverse_nearest_pitch(WorldPose(15.0, 0.0, 3.0, -30.0))
        self.assertEqual("OK", r.status)
        self.assertAlmostEqual(-49.0, r.achieved_pitch, delta=0.6)
        self.assertTrue(all(math.isfinite(v) for v in r.joints.as_list()))
        ok, _ = within_limits(r.joints)
        self.assertTrue(ok)


def panel_stub(online=False):
    panel = Mock()
    panel.show.remote = None
    panel.cache.snapshot.return_value = {"online": online}
    panel.link._t.connected = online
    panel.link.last_ok = True
    panel.link.last_ack = "OK pose"
    panel.link._cmd.return_value = []
    return panel


def hotspot_stub(online=False):
    from lamp_host.config import settings
    from lamp_host.world import ArmGeometry
    panel = panel_stub(online)
    panel.cfg = settings.load(settings.DEFAULT_PATH.with_name("settings.hotspot.yaml"))
    panel.geometry = ArmGeometry.from_config(panel.cfg)
    return panel


def connected_bridge():
    from contextlib import nullcontext
    bridge = SharedBridge(panel_stub(online=True))
    # Here we test wire commands. The lock and emergency stop run in test_unified.
    bridge.playback = lambda *args, **kwargs: nullcontext()
    return bridge


class TestBridgeParsing(unittest.TestCase):
    SAMPLE = (
        "state=IDLE  pose=(15.0, 0.0, 3.0)cm  pitch=-49.0\n"
        "   base=0.0  shoulder=115.7  elbow=-88.5  wrist=-76.2  ik=OK\n"
        "OK get\n"
    )

    def test_parse_get(self):
        state = parse_get(self.SAMPLE)
        self.assertIsNotNone(state)
        self.assertEqual("IDLE", state["state"])
        self.assertAlmostEqual(15.0, state["pose"]["x"])
        self.assertAlmostEqual(-49.0, state["pose"]["pitch"])
        self.assertAlmostEqual(115.7, state["joints"]["shoulder"])
        self.assertEqual("OK", state["ik"])
        self.assertTrue(state["connected"])

    def test_parse_get_incomplete(self):
        self.assertIsNone(parse_get("OK get\n"))
        self.assertIsNone(parse_get("state=IDLE\n"))

    def test_parse_arrived(self):
        ev = parse_arrived("EVT arm.arrived 15.0 0.0 3.0 -49.0")
        self.assertAlmostEqual(15.0, ev["x"])
        self.assertAlmostEqual(-49.0, ev["pitch"])
        self.assertIsNone(parse_arrived("OK pose"))

    def test_demo_state_is_usable_without_hardware(self):
        state = simulated_state()
        self.assertEqual("demo", state["source"])
        self.assertFalse(state["connected"])
        bridge = PreviewBridge()
        got = bridge.poll()
        self.assertEqual("demo", got["source"])
        self.assertEqual(state["joints"], got["joints"])

    def test_bridge_never_sends_motion(self):
        b = connected_bridge()
        b.link._cmd.return_value = self.SAMPLE.splitlines()
        self.assertTrue(b.poll()["connected"])
        b.link._cmd.assert_called_once_with("get")

    def test_move_to_is_explicit_and_uses_desk_frame(self):
        b = connected_bridge()
        h = desk_height()
        out = b.move_to(18.0, 5.0, 16.0, -45.0, 1200)
        self.assertTrue(out["sent"])
        b.link._cmd.assert_called_once_with(f"pose 18.0 5.0 {16.0 - h:.1f} -45.0 1200", timeout=2.0)
        self.assertAlmostEqual(16.0 - h, out["w_pose"][2], delta=1e-6)
        b.move_to(18.0, 0.0, 16.0, -45.0, 0)
        b.link._cmd.assert_called_with(f"pose 18.0 0.0 {16.0 - h:.1f} -45.0", timeout=2.0)

    def test_move_to_rejects_out_of_bounds(self):
        b = connected_bridge()
        for bad in ({"z": 99.0}, {"x": -50.0}, {"y": 80.0}, {"pitch": 46.0}):
            args = {"x": 15.0, "y": 0.0, "z": 15.0, "pitch": -30.0} | bad
            with self.assertRaises(ValueError):
                b.move_to(args["x"], args["y"], args["z"], args["pitch"])
        b.link._cmd.assert_not_called()
        self.assertIn("z", pose_bounds())
        self.assertEqual((10.0, 34.2), pose_bounds()["z"])


class TestFixedLimits(unittest.TestCase):
    """安全限位固定：z 下限 10（桌面保护），其余取逆运动学可达的最大范围。"""

    def test_fixed_bounds(self):
        self.assertEqual((0.0, 37.0), DEFAULT_BOUNDS["x"])
        self.assertEqual((-37.0, 37.0), DEFAULT_BOUNDS["y"])
        self.assertEqual((10.0, 34.2), DEFAULT_BOUNDS["z"])
        self.assertEqual((-77.3, 45.0), DEFAULT_BOUNDS["pitch"])
        self.assertEqual({k: list(v) for k, v in DEFAULT_BOUNDS.items()},
                         {k: list(v) for k, v in pose_bounds().items()})
        st = limits_state()
        self.assertEqual({k: list(v) for k, v in FIRMWARE_JOINT_LIMITS.items()}, st["joints"])
        self.assertEqual({k: list(v) for k, v in DEFAULT_BOUNDS.items()}, st["bounds"])

    def test_bounds_are_reachable_inside_not_outside(self):
        h = desk_height()
        # 边界内侧 IK 可解
        for x, y, z, pitch in [(37.0, 0.0, 14.9, 0.0), (0.0, 37.0, 14.9, 0.0),
                               (17.7, 0.0, 34.2, 0.0)]:
            r = inverse(WorldPose(x, y, z - h, pitch))
            self.assertEqual("OK", r.status, (x, y, z, pitch, r.status))
        # 超出最大值一点点就无解
        self.assertNotEqual("OK", inverse(WorldPose(37.1, 0.0, 14.9 - h, 0.0)).status)
        self.assertNotEqual("OK", inverse(WorldPose(17.7, 0.0, 34.3 - h, 0.0)).status)
        self.assertNotEqual("OK", inverse(WorldPose(15.0, 0.0, 10.0 - h, -77.4)).status)

    def test_pitch_bound_reachable_at_bottom(self):
        # z=10、pitch=-77.3 处刚好可解（对应关节角 肩90 / 肘-77.3 / 腕-90）
        h = desk_height()
        j = JointAngles(0.0, 90.0, -77.3, -90.0)
        pose = forward(j)
        ok, _ = within_limits(j)
        self.assertTrue(ok)
        self.assertAlmostEqual(10.0, pose.z + h, delta=0.06)
        self.assertGreaterEqual(pose.pitch, -77.3 - 1e-6)
        self.assertEqual("OK", inverse(WorldPose(pose.x, pose.y, pose.z, pose.pitch)).status)

    def test_short_head_preview_matches_panel(self):
        panel = hotspot_stub()
        geometry = panel.geometry
        limits = limits_state(panel.cfg, geometry=geometry)["bounds"]
        self.assertEqual(limits, {"x": [-3, 22.6], "y": [-22.6, 22.6],
                                  "z": [16, 47.1], "pitch": [-90, 90]})
        home = PreviewBridge(geometry).poll()
        self.assertFalse(home["connected"])
        self.assertEqual(home["joints"], vars(JointAngles()))
        pose = geometry.desk_pose(tuple(home["pose"].values()), base_deg=home["joints"]["base"])
        self.assertEqual(tuple(round(v, 2) for v in pose), (7.78, -3, 44.10, 19.68))
        self.assertLess(pose[2], limits["z"][1])
        wire = geometry.wire_pose((15, -3, 33, -30))
        self.assertEqual(wire, (29.7, 0, 9.1, -4.7))
        solution = inverse(WorldPose(*wire))
        self.assertTrue(solution.ok)
        self.assertTrue(geometry.shade.destination_clear(solution.joints, geometry))
        self.assertTrue(geometry.shade.safe_path(JointAngles(), solution.joints, geometry))


class TestMoveJoint(unittest.TestCase):
    def _bridge_with_get(self):
        b = connected_bridge()
        b.link.last_ack = "OK joint"
        # 让 poll 拿到一个已知姿态：其余三轴必须原样保留
        b.poll = lambda wait_s=0.35: {
            "joints": {"base": 12.0, "shoulder": 90.0, "elbow": -45.0, "wrist": -76.2},
            "connected": True, "state": "IDLE", "pose": {}, "ik": "OK", "ts": 0,
        }
        return b

    def test_move_joint_only_changes_wrist(self):
        b = self._bridge_with_get()
        out = b.move_joint("wrist", -60.0)
        self.assertEqual("joint 12.0 90.0 -45.0 -60.0", b.link._cmd.call_args.args[0])
        self.assertEqual(-60.0, out["joints"]["wrist"])
        self.assertEqual(12.0, out["joints"]["base"])

    def test_head_readback(self):
        b = self._bridge_with_get()
        b._query = lambda name: "  servo 2 :    4  (0.0 deg)" if name == "servo" else "  wrist       -85.3    -85.0     -0.3"
        self.assertEqual(b.head_state(), {"focus": 4, "wrist": -85.0})

    @patch("tools.arm_viewer.bridge.time.sleep")
    def test_focus_absolute(self, sleep):
        for target in (0, 317, 800, 801, 900):
            b = self._bridge_with_get()
            b.link.read_focus.side_effect = [4, target]
            b._query = Mock()
            self.assertEqual(b.set_focus(target)["actual"], target)
            b._query.assert_called_once_with(f"servo 2 {target} {max(500, abs(target-4)*2)}")

    def test_focus_limits(self):
        b = self._bridge_with_get()
        for target in (-1, 901, 1000, True, 1.5, "500", None):
            with self.assertRaises(ValueError):
                b.set_focus(target)
        b.link._cmd.assert_not_called()

    def test_joint_ack(self):
        b = self._bridge_with_get()
        for ack in ("ERR joint", "", "OK joint"):
            b.link.last_ack = ack
            if not ack:
                with self.assertRaises(ConnectionError):
                    b.move_joint("wrist", -40)
                continue
            self.assertEqual(b.move_joint("wrist", -40)["sent"], ack == "OK joint")

    def test_move_joint_rejects_bad_angle(self):
        b = self._bridge_with_get()
        with self.assertRaises(ValueError):
            b.move_joint("wrist", -120.0)
        b.link._cmd.assert_not_called()

    def test_move_joint_respects_firmware_limit(self):
        b = self._bridge_with_get()
        with self.assertRaises(ValueError):
            b.move_joint("wrist", 91.0)
        b.move_joint("wrist", 40.0)
        self.assertEqual("joint 12.0 90.0 -45.0 40.0", b.link._cmd.call_args.args[0])


class TestMotionOptIn(unittest.TestCase):
    def test_short_head_rejects_base_and_table_collisions_without_sending(self):
        try:
            from fastapi.testclient import TestClient
        except ImportError:
            self.skipTest("未装 fastapi")
        panel = hotspot_stub(online=True)
        with TestClient(create_app(panel, allow_motion=True)) as c:
            config = c.get("/api/config").json()
            self.assertEqual(config["bounds"], c.get("/api/limits").json()["bounds"])
            self.assertEqual(config["bounds"]["z"], [16, 47.1])
            self.assertEqual(config["preset_bounds"]["z"], [10, 34.2])
            self.assertEqual(config["outlet_pitch_deg"], -25.32)
            self.assertEqual(config["outlet_length_cm"], 2.27)
            self.assertEqual(config["settle_margin_cm"], .5)
            for z, pitch in ((28, -85), (16, -55)):
                pose = dict(x=15, y=-3, z=z, pitch=pitch)
                wire = panel.geometry.wire_pose(tuple(pose.values()))
                self.assertTrue(inverse(WorldPose(*wire)).ok)
                r = c.post("/api/move", json=pose)
                self.assertEqual(r.status_code, 400, r.text)
                self.assertIn("灯罩", r.json()["error"])
                self.assertFalse(r.json()["sent"])
        panel.link._cmd.assert_not_called()

    def test_move_route_absent_by_default(self):
        try:
            app = create_app(panel_stub(), allow_motion=False)
        except ImportError:
            self.skipTest("未装 fastapi（CI 的 host job 不装查看器依赖）")
        paths = [getattr(r, "path", "") for r in app.routes]
        self.assertIn("/api/state", paths)
        self.assertIn("/api/config", paths)
        self.assertIn("/api/limits", paths)          # 只读查询固定限位
        limits_routes = [r for r in app.routes if getattr(r, "path", "") == "/api/limits"]
        self.assertEqual(["GET"], sorted(
            m for r in limits_routes for m in getattr(r, "methods", ())))
        self.assertNotIn("/api/move", paths)
        self.assertNotIn("/api/focus", paths)
        self.assertNotIn("/api/joint", paths)        # 单关节下发需要运动开关

    def test_move_route_present_only_with_flag(self):
        try:
            app = create_app(panel_stub(), allow_motion=True)
        except ImportError:
            self.skipTest("未装 fastapi")
        paths = [getattr(r, "path", "") for r in app.routes]
        self.assertIn("/api/move", paths)
        self.assertIn("/api/focus", paths)
        self.assertIn("/api/joint", paths)
        route = next(r for r in app.routes if getattr(r, "path", "") == "/api/move")
        # Request 若被当成查询参数，端点会直接 422（类型标注必须模块级可解析）
        self.assertEqual([], [p.name for p in route.dependant.query_params])


# ---------------------------------------------------------------- 预设动作设置器
def _sample_preset(name="demo", **over):
    data = {
        "name": name, "label": "演示动作", "loop": False,
        "steps": [
            {"x": 15.0, "y": 0.0, "z": 16.0, "pitch": -30.0, "move_ms": 400, "hold_ms": 0},
            {"x": 18.0, "y": 4.0, "z": 17.0, "pitch": -35.0, "move_ms": 400, "hold_ms": 0},
        ],
    }
    data.update(over)
    return data


class TestPresetStore(unittest.TestCase):
    def test_explicit_geometry_does_not_inherit_legacy_limits(self):
        from lamp_host.config import settings
        from lamp_host.world import ArmGeometry
        cfg = settings.load(settings.DEFAULT_PATH.with_name("settings.hotspot.yaml"))
        geometry = ArmGeometry.from_config(cfg)
        with patch.dict(os.environ, {"LAMP_CFG": str(settings.DEFAULT_PATH)}):
            for step in (dict(x=-3, y=-15, z=33, pitch=-30),
                         dict(x=16, y=-3, z=33, pitch=45.1)):
                preset = validate_preset(_sample_preset(steps=[step]), geometry=geometry,
                                         adjust=True, check_reach=True)
                self.assertEqual({k: preset["steps"][0][k] for k in step}, step)

    def test_validate_preset_normalizes_and_rejects_bad_input(self):
        p = validate_preset(_sample_preset())
        self.assertEqual(p["version"], 1)
        self.assertEqual(len(p["steps"]), 2)
        self.assertEqual(p["steps"][0]["move_ms"], 400)
        with self.assertRaises(ValueError):
            validate_preset(_sample_preset(name="bad name"))
        with self.assertRaises(ValueError):
            validate_preset(_sample_preset(name="../evil"))
        with self.assertRaises(ValueError):
            validate_preset({"name": "x", "steps": []})
        with self.assertRaises(ValueError):
            validate_preset({"name": "x", "steps": [
                {"x": 99, "y": 0, "z": 16, "pitch": -30}]})
        with self.assertRaises(ValueError):
            validate_preset({"name": "x", "steps": [
                {"x": 15, "y": 0, "z": 16, "pitch": -30, "move_ms": 50}]})
        # 可达性校验：z=34 顶部 x=0 处逆解失败
        with self.assertRaises(ValueError):
            validate_preset({"name": "x", "steps": [
                {"x": 0, "y": 0, "z": 34, "pitch": 0}]}, check_reach=True)

    def test_project_preserves_other_fields(self):
        data = _sample_preset()
        data["steps"][0].update(x=99, z=40, focus=0, light={"brightness":60,"cct":30})
        data["steps"][1].update(x=0, y=0, z=34, pitch=0)
        saved = validate_preset(data, adjust=True, check_reach=True)
        for i, step in enumerate(saved["steps"]):
            self.assertTrue(inverse(WorldPose(step["x"],step["y"],round(step["z"]-12,1),step["pitch"])).ok)
            for k in ("move_ms","hold_ms","focus","light"):
                self.assertEqual(step.get(k), data["steps"][i].get(k))
        self.assertEqual(data["steps"][0]["x"], 99)

    def test_save_list_load_roundtrip(self):
        with tempfile.TemporaryDirectory() as tmp:
            with patch.dict(os.environ, {"LAMP_PRESET_DIR": tmp}):
                self.assertEqual(str(preset_dir()), tmp)
                saved = save_preset(_sample_preset("wave"))
                self.assertTrue((Path(tmp) / "wave.json").is_file())
                listed = list_presets()
                self.assertEqual([p["name"] for p in listed], ["wave"])
                self.assertEqual(saved, load_preset("wave"))
                # 同名覆盖
                save_preset(_sample_preset("wave", label="新说明"))
                self.assertEqual("新说明", load_preset("wave")["label"])
                # 坏文件不影响其它预设
                (Path(tmp) / "broken.json").write_text("{oops", encoding="utf-8")
                self.assertEqual(["wave"], [p["name"] for p in list_presets()])
                with self.assertRaises(ValueError):
                    load_preset("../etc/passwd")


class FakePresetBridge:
    """记录 move_to 调用；可配置连接状态、BUSY 次数、stop 调用。"""

    def __init__(self, connected=True, busy_times=0):
        self.connected = connected
        self.busy_times = int(busy_times)
        self.calls = []
        self.stop_calls = 0
        self._lock = threading.Lock()

    def move_to(self, x, y, z, pitch, ms):
        with self._lock:
            self.calls.append((x, y, z, pitch, ms))
            busy = self.busy_times > 0
            if busy:
                self.busy_times -= 1
        if busy:
            return {"sent": True, "reply": ["pose BUSY ik=OK", "ERR pose"]}
        return {"sent": True, "reply": ["pose OK ik=OK", "OK pose"]}

    def stop(self):
        self.stop_calls += 1
        return {"sent": True, "reply": ["OK stop"]}


def _wait_idle(player, timeout=5.0):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if not player.playing:
            return True
        time.sleep(0.02)
    return False


class TestReconnect(unittest.TestCase):
    def test_reconnect_only_reads(self):
        bridge = connected_bridge()
        bridge.on_disconnect = Mock()
        bridge.link._cmd.return_value = TestBridgeParsing.SAMPLE.splitlines()
        self.assertTrue(bridge.poll()["connected"])
        bridge.link._t.connected = False
        self.assertFalse(bridge.poll()["connected"])
        bridge.on_disconnect.assert_called_once()
        bridge.link._t.connected = True
        self.assertTrue(bridge.poll()["connected"])
        self.assertEqual([c.args[0] for c in bridge.link._cmd.call_args_list], ["get", "get"])

    def test_silent_link(self):
        bridge = connected_bridge()
        bridge.on_disconnect = Mock()
        self.assertFalse(bridge.poll()["connected"])
        bridge.on_disconnect.assert_called_once()

    def test_disconnect_interrupts_hold(self):
        bridge = FakePresetBridge()
        player = PresetPlayer(bridge)
        player.play(_sample_preset())
        for _ in range(50):
            if bridge.calls:
                break
            time.sleep(0.005)
        player.disconnected()
        self.assertTrue(_wait_idle(player))
        self.assertEqual(len(bridge.calls), 1)
        self.assertEqual(player.state["state"], "error")


class TestPresetFocus(unittest.TestCase):
    def test_round_trip(self):
        data = _sample_preset()
        data["steps"][0]["focus"] = 900
        with tempfile.TemporaryDirectory() as td, patch.dict(os.environ, {"LAMP_PRESET_DIR": td}):
            save_preset(data)
            result = load_preset(data["name"])
        self.assertEqual(result["steps"][0]["focus"], 900)
        self.assertNotIn("focus", result["steps"][1])
        for bad in (-1, 901, None, True, 1.5, "20"):
            data["steps"][1]["focus"] = bad
            with self.assertRaises(ValueError):
                validate_preset(data)

    def test_both_players(self):
        from lamp_host.behavior import play
        data = _sample_preset()
        data["steps"][0]["focus"] = 0
        data["steps"].append(dict(data["steps"][1], focus=800, move_ms=600))
        data["steps"].append(dict(data["steps"][1], focus=900, move_ms=500))
        b = FakePresetBridge()
        b.preset_focus = Mock()
        player = PresetPlayer(b)
        player.play(data)
        self.assertTrue(_wait_idle(player))
        self.assertEqual(player.state["state"], "idle")
        from lamp_host.world import ArmGeometry
        rt = Mock(selected_presets={"demo": data}, geometry=ArmGeometry(desk_height()), pose_bounds={})
        rt.link.pose.return_value = ["pose ACCEPTED"]
        rt.link.preset_focus.return_value = []
        rt.link.last_ok = True
        rt._arm_bus_ready.return_value = (True, "")
        with patch("lamp_host.behavior.library", return_value=rt.selected_presets):
            self.assertTrue(play(rt, "demo")[0])
        for device in (b, rt.link):
            self.assertEqual([c.args for c in device.preset_focus.call_args_list],
                             [(0, 400), (800, 600), (900, 500)])

    def test_id2_wire_format(self):
        from lamp_host.link.device_link import DeviceLink
        b = connected_bridge()
        b._query = Mock()
        b.preset_focus(0, 400)
        b._query.assert_called_once_with("servo 2 0 400")
        link = Mock()
        for bad in (-1, 901, 996, True, 900.0):
            with self.assertRaises(ValueError):
                DeviceLink.preset_focus(link, bad, 600)
        link._cmd.assert_not_called()
        DeviceLink.preset_focus(link, 900, 600)
        link._cmd.assert_called_once_with("servo 2 900 600")


class TestPresetPlayer(unittest.TestCase):
    def test_guarded_wait_can_be_stopped_locally_or_from_main_panel(self):
        from lamp_host.link.device_link import DeviceLink
        from tests.fake_device import MemoryTransport

        class MovingTransport(MemoryTransport):
            def send_line(self, line):
                super().send_line(line)
                if line.startswith("pose "):
                    self.arm.busy = True
                if line == "status" and self.arm.busy:
                    waiting.set()

        for local_stop in (True, False):
            with self.subTest(local_stop=local_stop):
                waiting = threading.Event()
                panel = hotspot_stub(online=True)
                transport = MovingTransport()
                panel.link = DeviceLink(transport, geometry=panel.geometry, cmd_timeout=.3)
                panel.rt._stop = threading.Event()
                panel.rt._utter_lock = threading.Lock()
                panel.rt._arm_bus_ready.return_value = (True, "")
                player = PresetPlayer(SharedBridge(panel), geometry=panel.geometry)
                step = dict(x=15, y=-3, z=33, pitch=-30, move_ms=200, hold_ms=0)
                player.play(_sample_preset(steps=[step, step]))
                self.assertTrue(waiting.wait(2))
                if local_stop:
                    player.stop()
                else:
                    panel.link.stop()
                self.assertTrue(_wait_idle(player, timeout=1))
                self.assertFalse(panel.rt._utter_lock.locked())
                self.assertEqual(player.state["state"], "idle" if local_stop else "error")
                self.assertEqual(transport.commands.count("stop"), 1)
                self.assertEqual(sum(cmd.startswith("pose ") for cmd in transport.commands), 1)

    def test_guarded_sequence_requires_idle_before_next_point(self):
        from contextlib import nullcontext
        panel = hotspot_stub(online=True)
        bridge = SharedBridge(panel)
        bridge.playback = nullcontext
        panel.link.wait_idle.side_effect = RuntimeError("未确认静止")
        player = PresetPlayer(bridge, geometry=panel.geometry)
        step = dict(x=15, y=-3, z=33, pitch=-30, move_ms=200, hold_ms=0)
        player.play(_sample_preset(steps=[step, step]))
        self.assertTrue(_wait_idle(player))
        self.assertEqual(player.state["state"], "error")
        self.assertIn("未确认静止", player.state["error"])
        panel.link.wait_idle.assert_called_once()
        panel.link.check_pose_path.assert_called_once_with((29.7, 0, 9.1, -4.7))
        panel.link._cmd.assert_called_once_with("pose 29.7 0.0 9.1 -4.7 200", timeout=2.0)

    def test_play_requires_connected_bridge(self):
        player = PresetPlayer(FakePresetBridge(connected=False))
        with self.assertRaises(ValueError):
            player.play(_sample_preset())

    def test_plays_steps_in_order_and_finishes_idle(self):
        bridge = FakePresetBridge()
        player = PresetPlayer(bridge)
        preset = player.play(_sample_preset())
        self.assertEqual(2, len(preset["steps"]))
        self.assertTrue(_wait_idle(player))
        self.assertEqual(
            # 两个原始 pitch 均不可达，按固件退让策略保持 xyz。
            [(15.0, 0.0, 16.0, -44.5, 400), (18.0, 4.0, 17.0, -37.9, 400)],
            bridge.calls)
        st = player.state
        self.assertEqual(("idle", 2, ""), (st["state"], st["index"], st["error"]))

    def test_busy_reply_is_retried_instead_of_failing(self):
        bridge = FakePresetBridge(busy_times=1)
        player = PresetPlayer(bridge)
        player.play({"name": "one", "steps": [
            {"x": 15, "y": 0, "z": 16, "pitch": -30, "move_ms": 200, "hold_ms": 0}]})
        self.assertTrue(_wait_idle(player))
        self.assertEqual(2, len(bridge.calls))
        self.assertEqual("idle", player.state["state"])
        self.assertEqual("", player.state["error"])

    def test_stop_interrupts_loop_and_sends_stop(self):
        bridge = FakePresetBridge()
        player = PresetPlayer(bridge)
        player.play({"name": "loop", "loop": True, "steps": [
            {"x": 15, "y": 0, "z": 16, "pitch": -30, "move_ms": 500, "hold_ms": 500}]})
        end = time.monotonic() + 2.0
        while not bridge.calls and time.monotonic() < end:
            time.sleep(0.01)
        self.assertTrue(bridge.calls)
        with self.assertRaises(ValueError):
            player.play(_sample_preset())          # 播放中不允许重复开播
        st = player.stop()
        self.assertEqual(1, bridge.stop_calls)
        self.assertEqual("idle", st["state"])
        n = len(bridge.calls)
        time.sleep(0.2)
        self.assertEqual(n, len(bridge.calls))      # 停止后不再下发

    def test_firmware_rejection_sets_error_state(self):
        class RejectBridge(FakePresetBridge):
            def move_to(self, *a, **kw):
                return {"sent": True, "reply": ["pose OUT_OF_REACH ik=OUT_OF_REACH",
                                                "ERR pose"]}
        player = PresetPlayer(RejectBridge())
        player.play({"name": "bad", "steps": [
            {"x": 15, "y": 0, "z": 16, "pitch": -30, "move_ms": 200, "hold_ms": 0}]})
        self.assertTrue(_wait_idle(player))
        self.assertEqual("error", player.state["state"])
        self.assertIn("固件拒绝", player.state["error"])


class TestPresetRoutes(unittest.TestCase):
    def test_legacy_preset_list_marks_adjusted_steps_without_overwriting(self):
        try:
            from fastapi.testclient import TestClient
        except ImportError:
            self.skipTest("未装 fastapi")
        panel = hotspot_stub()
        with tempfile.TemporaryDirectory() as tmp, patch.dict(os.environ, {"LAMP_PRESET_DIR": tmp}):
            preset = _sample_preset(steps=[dict(x=24.8, y=-2, z=28.1, pitch=-30),
                                           dict(x=15, y=-3, z=33, pitch=-30)])
            path = Path(tmp) / "demo.json"
            original = json.dumps(preset)
            path.write_text(original, encoding="utf-8")
            with TestClient(create_app(panel)) as c:
                [listed] = c.get("/api/presets").json()["presets"]
            self.assertEqual(listed["adjusted_steps"], [1])
            self.assertNotIn("_requested", listed)
            self.assertLessEqual(listed["steps"][0]["x"], 22.6)
            self.assertEqual(path.read_text(encoding="utf-8"), original)

    def test_save_list_and_play_share_panel_limits(self):
        try:
            from fastapi.testclient import TestClient
        except ImportError:
            self.skipTest("未装 fastapi")
        from lamp_host.config import settings
        panel = hotspot_stub()
        # 现场机型可以越过 X=0，但面板进一步收窄到 -1.5，预设应严格跟随面板。
        panel.cfg["safety"]["pose_bounds"]["x"][0] = -1.5
        step = dict(x=-3, y=-15, z=33, pitch=-30, move_ms=200, hold_ms=0)
        data = _sample_preset(steps=[step])
        expected = dict(step, x=-1.5)
        with tempfile.TemporaryDirectory() as tmp, patch.dict(os.environ, {
                "LAMP_PRESET_DIR": tmp, "LAMP_CFG": str(settings.DEFAULT_PATH)}):
            app = create_app(panel, allow_motion=True)
            player = app.state.preset_player
            player.bridge = FakePresetBridge()
            with TestClient(app) as c:
                saved = c.post("/api/presets", json=data)
                self.assertEqual(200, saved.status_code, saved.text)
                self.assertEqual(saved.json()["preset"]["steps"], [expected])
                self.assertEqual(c.get("/api/presets").json()["presets"][0]["steps"], [expected])
                played = c.post("/api/presets/play", json=data)
                self.assertEqual(200, played.status_code, played.text)
                self.assertEqual(played.json()["steps"], [expected])
                self.assertTrue(_wait_idle(player))
                self.assertEqual(player.bridge.calls, [(-1.5, -15, 33, -30, 200)])

    def _client(self, allow_motion):
        try:
            from fastapi.testclient import TestClient
            app = create_app(panel_stub(), allow_motion=allow_motion)
        except ImportError:
            self.skipTest("未装 fastapi")
        return TestClient(app)

    def test_preset_crud_routes(self):
        with tempfile.TemporaryDirectory() as tmp:
            with patch.dict(os.environ, {"LAMP_PRESET_DIR": tmp}):
                with self._client(allow_motion=True) as c:
                    r = c.post("/api/presets", json=_sample_preset("abc"))
                    self.assertEqual(200, r.status_code)
                    self.assertEqual("abc", r.json()["preset"]["name"])
                    listed = c.get("/api/presets").json()["presets"]
                    self.assertEqual(["abc"], [p["name"] for p in listed])
                    bad = c.post("/api/presets", json=_sample_preset(name="bad name"))
                    self.assertEqual(400, bad.status_code)
                    self.assertIn("预设名称", bad.json()["error"])
                    # 演示模式未连设备：能明确拒绝真机播放
                    play = c.post("/api/presets/play", json=_sample_preset("abc"))
                    self.assertEqual(400, play.status_code)
                    self.assertIn("未连接", play.json()["error"])
                    stop = c.post("/api/presets/stop")
                    self.assertEqual(200, stop.status_code)

    def test_play_routes_absent_without_allow_motion(self):
        with self._client(allow_motion=False) as c:
            config = c.get("/api/config").json()
            self.assertEqual(config["bounds"], config["preset_bounds"])
            paths = [getattr(r, "path", "") for r in c.app.routes]
            self.assertIn("/api/presets", paths)
            self.assertNotIn("/api/presets/play", paths)
            self.assertNotIn("/api/presets/stop", paths)
            self.assertEqual(200, c.get("/api/presets").status_code)
            self.assertEqual(200, c.get("/api/presets/status").status_code)

    def test_index_page_has_wired_preset_panel(self):
        html = (Path(__file__).resolve().parents[1] / "tools" / "arm_viewer" /
                "static" / "index.html").read_text(encoding="utf-8")
        for needle in ("psAdd", "psUpdate", "psApplyTime", "psSave", "psExport",
                       "psImportFile", "psPlay", "psStop", "psInit()",
                       "function psRefreshLibrary", "async function psTick",
                       "$('psAdd').onclick=psAdd"):
            self.assertIn(needle, html)
        self.assertIn("/api/presets/play", html)
        self.assertNotIn("x 0–37", html)
        self.assertNotIn("z:[10,34.2]", html)
        self.assertIn("presetHeightIssue(data.steps)", html)
        self.assertIn("inverseReason(result)", html)


if __name__ == "__main__":
    unittest.main()
