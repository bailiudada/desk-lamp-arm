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
        self.assertIn('href="/viewer/"',self.client.get("/").text)
        page = self.client.get("/viewer/")
        self.assertIn(self.panel.token,page.text)
        self.assertNotIn("cdn.jsdelivr",page.text)
        self.assertEqual(self.client.get("/viewer/api/state").status_code,403)
        with self.client.websocket_connect("ws://127.0.0.1:8080/viewer/ws?token="+self.panel.token) as ws:
            self.assertEqual(ws.receive_json()["source"],"shared")
        self.assertEqual(self.client.get("/viewer/api/head",headers=self.key).json()["focus"],
                         self.transport.arm.focus)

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
