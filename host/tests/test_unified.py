"""总入口和共用主控的回归测试，无需真机、外网、相机。"""
import time
import unittest
from unittest.mock import patch

try:
    from fastapi.testclient import TestClient
    from lamp_host.panel.app import PanelRuntime
    from lamp_host.panel.show import Remote
    from tests.fake_device import MemoryTransport
    from lamp_host.link.device_link import DeviceLink
    from lamp_host.runtime import Runtime
    from lamp_host.tracking import Target
    from lamp_host import launcher
except ImportError as exc:
    raise unittest.SkipTest(str(exc))


class SharedViewer(unittest.TestCase):
    def setUp(self):
        self.transport = MemoryTransport()
        rt = Runtime({}, False, True, False)
        rt.link = DeviceLink(self.transport, cmd_timeout=.3, desk_height_cm=12)
        self.panel = rt.panel = PanelRuntime(rt, {"panel":{"unified":True}})
        self.addCleanup(self.panel.stop)
        self.panel.cache.refresh_once()
        self.client = TestClient(self.panel.app, base_url="http://127.0.0.1:8080")
        self.key = {"X-Panel-Token":self.panel.token}

    def test_page_and_auth(self):
        main = self.client.get("/").text
        self.assertIn('href="/viewer/"', main)
        for field in ("focus-slider", "focus-target", "focus-actual", "btn-focus-read", "btn-focus-send"):
            self.assertIn(f'id="{field}"', main)
        for field in ("focus-slider", "focus-target"):
            self.assertRegex(main, f'id="{field}"[^>]*max="900"')
        self.assertIn('data-focus="900"', main)
        self.assertEqual(self.client.get("/api/state",headers=self.key).json()["panel"]["focus_max"], 900)
        page = self.client.get("/viewer/")
        for field in ("focusTarget", "psFocus"):
            self.assertRegex(page.text, f'id="{field}"[^>]*max="900"')
        self.assertEqual(self.client.get("/viewer/api/config",headers=self.key).json()["focus_max"], 900)
        self.assertIn(self.panel.token,page.text)
        self.assertNotIn("cdn.jsdelivr",page.text)
        self.assertEqual(self.client.get("/viewer/api/state").status_code,403)
        with self.client.websocket_connect("ws://127.0.0.1:8080/viewer/ws?token="+self.panel.token) as ws:
            self.assertEqual(ws.receive_json()["source"],"shared")
        self.assertEqual(self.client.get("/viewer/api/head",headers=self.key).json()["focus"],
                         self.transport.arm.focus)

    def test_brightness_api_and_legacy(self):
        def light(bri, cct):
            return self.client.post("/api/light", headers=self.key, json={"brightness": bri, "cct": cct})
        self.transport.commands.clear()
        for bri,cct in ((-1,50),(201,50),(255,50),(1.5,50),(True,50),(200,101),(1,"10")):
            self.assertEqual(light(bri,cct).status_code, 422)
        self.assertEqual(self.transport.commands, [])
        for bri in (100,101,200,0):
            self.assertTrue(light(bri,100).json()["ok"])
            self.panel.cache.refresh_once()
            state = self.client.get("/api/state",headers=self.key).json()["device"]["status"]["light"]
            self.assertEqual((state["brightness"],state["cct"],state["bri_max"]), (bri,100,200))
        self.transport.arm.bri_max = 100
        self.panel.cache.refresh_once()
        self.assertEqual(self.panel.cache.snapshot()["status"]["light"]["bri_max"], 100)
        self.assertEqual(light(200,50).status_code,400)
        command = self.client.post("/api/command", headers=self.key, json={"line":"light 200 50"})
        self.assertEqual(command.status_code,400)
        self.assertEqual(self.transport.arm.light,(0,100))
        self.assertTrue(light(100,50).json()["ok"])

    def test_legacy_board_blocks_high_preset_before_motion(self):
        self.transport.arm.bri_max = 100
        self.transport.commands.clear()
        step = dict(x=24,y=0,z=28,pitch=-14,move_ms=800,hold_ms=0)
        r = self.client.post("/viewer/api/presets/play", headers=self.key,
                             json=dict(name="high", steps=[step, dict(step,light=dict(brightness=200,cct=50))]))
        self.assertTrue(r.json()["ok"])
        self.panel.viewer_player._thread.join(2)
        self.assertIn("升级", self.panel.viewer_player.state["error"])
        self.assertFalse(any(c.startswith(("pose ", "light ")) for c in self.transport.commands))

    def test_focus_read_auth_and_validation(self):
        self.transport.commands.clear()
        self.assertEqual(self.client.get("/api/focus").status_code, 403)
        self.assertEqual(self.client.post("/api/focus", json={"target": 17}).status_code, 403)
        for invalid in (-1, 901, 1000, 4.5, True, "15", None):
            response = self.client.post("/api/focus", headers=self.key, json={"target": invalid})
            self.assertEqual(response.status_code, 422)
            response = self.client.post("/viewer/api/focus", headers=self.key, json={"target": invalid})
            self.assertEqual(response.status_code, 400)
        self.assertFalse(self.transport.commands)
        for actual in (0, 900, 996):
            self.transport.arm.focus = actual
            result = self.client.get("/api/focus", headers=self.key)
            self.assertEqual(result.json(), {"actual": actual})
        self.assertEqual(self.transport.commands, ["servo"] * 3)

    @patch("tools.arm_viewer.bridge.time.sleep")
    def test_manual_focus_only_moves_id2_and_retains_tracking(self, sleep):
        tr = self.panel.rt.tracking
        tr.target = Target("42", "手机", (48, 0, 0), (15, 0, 32, -45), True, focus=400)
        self.transport.commands.clear()
        for before, target in [(400, 401), (401, 0), (0, 900), (900, 801), (801, 800), (800, 317), (317, 317)]:
            result = self.client.post("/api/focus", headers=self.key, json={"target": target})
            self.assertEqual(result.json(), dict(ok=True, before=before, actual=target, target=target))
        writes = [cmd for cmd in self.transport.commands if cmd not in ("servo", "status", "ver")]
        self.assertEqual(writes, ["servo 2 401 500", "servo 2 0 802", "servo 2 900 1800",
                                  "servo 2 801 500", "servo 2 800 500", "servo 2 317 966"])
        self.assertTrue(tr.snapshot()["active"])
        self.assertFalse(tr.snapshot()["auto_focus"])
        self.assertEqual(tr.snapshot()["object_id"], "42")
        self.assertEqual(self.client.get("/viewer/api/head", headers=self.key).json()["focus"], 317)

    def test_focus_busy_and_missing_readback_never_move(self):
        def send():
            return self.client.post("/api/focus", headers=self.key, json={"target": 0})

        self.transport.commands.clear()
        with self.panel.rt._utter_lock:
            self.assertEqual(send().status_code, 409)
        with self.panel.link.motion_sequence():
            self.assertEqual(send().status_code, 409)
        self.transport.arm.action = "breathe"
        self.assertEqual(send().status_code, 409)
        self.transport.arm.action = ""
        self.transport.arm.focus = "no-reply"
        self.assertEqual(self.client.get("/api/focus", headers=self.key).status_code, 503)
        self.assertFalse(send().is_success)
        self.assertTrue(set(self.transport.commands) <= {"status", "ver", "servo"})
        self.assertFalse(self.panel.rt._utter_lock.locked())

    @patch("tools.arm_viewer.bridge.time.sleep")
    def test_focus_outside_travel_is_not_success_even_within_tolerance(self, sleep):
        self.transport.commands.clear()
        with patch.object(self.panel.link, "read_focus", side_effect=[400, 903]):
            result = self.client.post("/viewer/api/focus", headers=self.key, json={"target": 900})
        self.assertEqual(result.json(), dict(ok=False, target=900, before=400, actual=903))
        self.assertEqual([c for c in self.transport.commands if c.startswith("servo ")], ["servo 2 900 1000"])

    @patch("tools.arm_viewer.bridge.time.sleep")
    def test_focus_unconfirmed_no_retry(self, sleep):
        for reading in (280, RuntimeError("无回包")):
            self.transport.commands.clear()
            with patch.object(self.panel.link, "read_focus", side_effect=[400, reading]):
                result = self.client.post("/api/focus", headers=self.key, json={"target": 300})
            if reading == 280:
                self.assertEqual(result.json(), dict(ok=False, target=300, before=400, actual=280))
            else:
                self.assertIn("已下发", result.json()["detail"])
            self.assertEqual([c for c in self.transport.commands if c.startswith("servo ")],
                             ["servo 2 300 500"])

    def test_shared_motion_and_busy(self):
        data = dict(x=24,y=0,z=28,pitch=-14,ms=800)
        with self.panel.rt._utter_lock:
            response = self.client.post("/viewer/api/move",json=data,headers=self.key)
            self.assertEqual(response.status_code,409)
        response = self.client.post("/viewer/api/move",json=data,headers=self.key)
        self.assertEqual(response.status_code,200,response.text)
        sent = [c for c in self.transport.commands if c.startswith("pose ")]
        self.assertEqual(sent,["pose 24.0 0.0 16.0 -14.0 800"])
        response = self.client.post("/viewer/api/joint",headers=self.key,
                                    json=dict(name="wrist",angle=-25,ms=900))
        self.assertTrue(response.json()["sent"],response.text)
        self.assertEqual(self.transport.arm.joints["wrist"],-25)

    def test_mobile_stop_interrupts_3d_hold(self):
        remote = Remote(self.panel,dict(ip="192.168.0.2",network="192.168.0.0/24"),8088)
        step = dict(x=24,y=0,z=28,pitch=-14,move_ms=800,hold_ms=3000,focus=400,
                    light=dict(brightness=65,cct=30))
        r = self.client.post("/viewer/api/presets/play",headers=self.key,
                             json=dict(name="smoke",steps=[step,step]))
        self.assertEqual(r.status_code,200,r.text)
        for _ in range(100):
            if "light 65 30" in self.transport.commands:
                break
            time.sleep(.01)
        self.assertIn("light 65 30",self.transport.commands)
        focus = self.client.post("/api/focus", headers=self.key, json={"target": 800})
        self.assertEqual(focus.status_code, 409)
        self.assertEqual(self.transport.arm.focus,400)
        self.assertTrue(remote.stop()["ok"])
        self.panel.viewer_player._thread.join(1)
        self.assertFalse(self.panel.viewer_player.playing)
        self.assertFalse(self.panel.rt._utter_lock.locked())
        self.assertEqual(sum(c.startswith("pose ") for c in self.transport.commands),1)

    def test_quit(self):
        self.assertEqual(self.client.post("/api/show",json={"quit":True}).status_code,403)
        r=self.client.post("/api/show",headers=self.key,json={"quit":True})
        self.assertTrue(r.json()["closed"])
        self.assertTrue(self.panel.rt._stop.is_set())


class LauncherLifecycle(unittest.TestCase):
    @patch.object(launcher,"_wait_port",return_value=True)
    @patch.object(launcher,"existing_panel",return_value=False)
    @patch.object(launcher.subprocess,"Popen")
    def test_clean_exit_is_not_restarted(self,spawn,*_):
        spawn.return_value.poll.side_effect = [None,0,0]
        self.assertEqual(launcher.run_full(launcher.HOTSPOT,debug=True,wifi=True,no_browser=True),0)
        spawn.assert_called_once()
        args=spawn.call_args.args[0]
        for flag in ["--unified","--debug-only","--wifi","--no-voice"]:
            self.assertIn(flag,args)
