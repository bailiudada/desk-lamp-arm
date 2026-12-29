"""展示遥控不接真机和扬声器。"""
import asyncio
import threading
import time
import unittest
from unittest.mock import Mock, patch

try:
    import httpx
    from fastapi import HTTPException
    from lamp_host.panel.show import Remote, SCENES
    from lamp_host.runtime import Runtime
except ImportError as exc:
    raise unittest.SkipTest(str(exc))


class ShowTests(unittest.TestCase):
    def setUp(self):
        self.panel = Mock()
        rt = self.panel.rt = Runtime({}, False, True, False)
        rt.link = Mock(last_ok=True, motion_epoch=0)
        rt.link.servo_bus_alive.return_value = (True, "")
        self.panel.cache.snapshot.return_value = {"online": True}
        self.panel._voice_state.return_value = {"running": False}
        self.remote = Remote(self.panel, dict(ip="192.168.0.2",network="192.168.0.0/24"),8088)

    def wait(self):
        end = time.monotonic()+3
        while self.remote.busy and time.monotonic()<end:
            time.sleep(.01)
        self.assertFalse(self.remote.busy)

    @patch("lamp_host.panel.show.secrets.randbelow",return_value=7)
    def test_four_digit_pin(self, draw):
        remote = Remote(self.panel,self.remote.address,8088)
        draw.assert_called_once_with(10000)
        self.assertEqual(remote.pin,"0007")

        async def check():
            transport = httpx.ASGITransport(app=remote.app,client=("192.168.0.3",1234))
            async with httpx.AsyncClient(transport=transport,base_url=remote.url) as client:
                for pin in ("00000007","7","0006"):
                    self.assertEqual((await client.post("/pair",headers={"x-show-pin":pin})).status_code,403)
                auth = await client.post("/pair",headers={"x-show-pin":"0007"})
                self.assertEqual(auth.json()["key"],remote.token)
        asyncio.run(check())

    def test_access(self):
        async def check(peer):
            transport = httpx.ASGITransport(app=self.remote.app,client=(peer,1234))
            async with httpx.AsyncClient(transport=transport,base_url=self.remote.url) as client:
                if peer.startswith("10."):
                    self.assertEqual((await client.get("/")).status_code,403)
                    return
                self.assertEqual((await client.post("/do",json={"cmd":"stop"})).status_code,401)
                self.assertEqual((await client.post("/pair",headers={"x-show-pin":"bad"})).status_code,403)
                auth = await client.post("/pair",headers={"x-show-pin":self.remote.pin})
                client.headers["x-show-key"] = auth.json()["key"]
                self.assertEqual((await client.get("/state")).status_code,200)
                self.assertEqual((await client.get("/api/show")).status_code,404)
                self.assertEqual((await client.get("/state",headers={"origin":"http://other"})).status_code,403)
                self.remote.active = False
                self.assertEqual((await client.post("/do",json={"cmd":"stop"})).status_code,403)
        asyncio.run(check("10.0.0.2"))
        asyncio.run(check("192.168.0.3"))
        self.panel.rt.link.stop.assert_not_called()

    def test_reject(self):
        for cmd,arg in [("action","raw"),("focus",401),("focus",901),("focus",True),
                        ("light",dict(brightness=201,cct=50)),("light",dict(brightness=200,cct=101)),
                        ("light",dict(brightness=True,cct=50)),("preset","../bad")]:
            with self.assertRaises(HTTPException):
                self.remote.submit(cmd,arg)

    def test_mobile_brightness(self):
        from lamp_host.link.device_link import DeviceLink
        from tests.fake_device import MemoryTransport
        transport = MemoryTransport()
        self.panel.rt.link = DeviceLink(transport, cmd_timeout=.3)
        for bri in (0, 100, 101, 200):
            self.remote.submit("light", {"brightness": bri, "cct": 55})
            self.wait()
            self.assertTrue(self.remote.result["ok"],self.remote.result)
            self.assertEqual(transport.arm.light, (bri, 55))

    @patch("lamp_host.behavior.delay")
    def test_mobile_focus(self, delay):
        from lamp_host.link.device_link import DeviceLink
        from tests.fake_device import MemoryTransport
        self.assertEqual(self.remote.state()["focus_levels"], (0, 400, 900))
        transport = MemoryTransport()
        self.panel.rt.link = DeviceLink(transport, cmd_timeout=.3, desk_height_cm=12)
        for target in (800, 900):
            transport.arm.focus = 0
            self.remote.submit("focus", target)
            self.wait()
            self.assertTrue(self.remote.result["ok"], self.remote.result)
            self.assertEqual(transport.arm.focus, target)
        self.assertEqual([c for c in transport.commands if c.startswith("servo ")],
                         ["servo 2 800 1600", "servo 2 900 1800"])

    @patch("lamp_host.behavior.delay")
    @patch("lamp_host.panel.show.WindowsSpeaker")
    def test_show_restores_new_focus_endpoint_only_if_in_range(self, speaker, delay):
        link = self.welcome_link()
        link.read_focus.side_effect = [996]
        self.remote.submit("scene","welcome")
        self.wait()
        self.assertFalse(self.remote.result["ok"])
        link.preset_focus.assert_not_called()
        link.pose.assert_not_called()
        link.read_focus.side_effect = [900, 400, 900]
        self.remote.submit("scene","welcome")
        self.wait()
        self.assertTrue(self.remote.result["ok"], self.remote.result)
        link.preset_focus.assert_called_with(900, 1000)

    @patch("lamp_host.panel.show.WindowsSpeaker")
    def test_phone(self,speaker):
        self.remote.submit("scene","phone")
        self.wait()
        speaker.return_value.__enter__.return_value.speak.assert_called_once_with(SCENES["phone"][2])
        self.assertTrue(self.remote.result["ok"],self.remote.result)
        self.panel.rt.link.action.assert_called_once_with("shake")

    @patch("lamp_host.panel.show.WindowsSpeaker")
    def test_offline(self,speaker):
        self.panel.cache.snapshot.return_value = {}
        self.remote.submit("scene","phone")
        self.wait()
        self.assertIn("离线",self.remote.result["message"])
        self.panel.rt.link.action.assert_not_called()

    @patch("lamp_host.panel.show.WindowsSpeaker")
    def test_stop_during_speech(self,speaker):
        entered, release = threading.Event(), threading.Event()
        speaker.return_value.__enter__.return_value.speak.side_effect = lambda _: (entered.set(),release.wait(3))
        self.remote.submit("scene","phone")
        self.assertTrue(entered.wait(2))
        with self.assertRaises(HTTPException):
            self.remote.submit("action","nod")
        self.remote.submit("stop",None)
        release.set()
        self.wait()
        self.panel.rt.link.stop.assert_called_once()
        self.panel.rt.link.action.assert_not_called()



    @patch("lamp_host.link.device_link.socket.create_connection")
    def test_outside_hotspot(self, connect):
        from lamp_host.link.device_link import ReconnectingTcpTransport
        transport = ReconnectingTcpTransport("172.20.10.10")
        transport.connect_allowed = lambda: False
        self.assertFalse(transport._ensure())
        connect.assert_not_called()

    def welcome_link(self):
        from lamp_host.link.device_link import DeviceLink
        self.panel.rt.panel = self.panel
        link = self.panel.rt.link = DeviceLink(Mock(), desk_height_cm=12)
        link.wait_idle = Mock()
        link.servo_bus_alive = Mock(return_value=(True, ""))
        def status():
            link.last_ok = True
            return Mock(light_bri=46, light_cct=52)
        link.status = status
        link.read_focus = Mock(side_effect=[135,400,135])
        link.light = Mock(return_value=[])
        link.pose = Mock(return_value=[])
        link.preset_focus = Mock(return_value=[])
        return link

    @patch("lamp_host.behavior.delay")
    @patch("lamp_host.panel.show.WindowsSpeaker")
    def test_missing_welcome_preset_sends_nothing(self, speaker, delay):
        link = self.welcome_link()
        with patch("lamp_host.behavior.library", return_value={}):
            self.remote.submit("scene", "welcome")
            self.wait()
        self.assertFalse(self.remote.result["ok"])
        link.light.assert_not_called()
        link.pose.assert_not_called()
        link.preset_focus.assert_not_called()

    @patch("lamp_host.behavior.delay")
    @patch("lamp_host.panel.show.WindowsSpeaker")
    def test_welcome(self, speaker, delay):
        from lamp_host.panel.performances import WELCOME_LINES
        link = self.welcome_link()
        self.remote.submit("scene","welcome")
        self.wait()
        self.assertTrue(self.remote.result["ok"],self.remote.result)
        self.assertEqual(link.pose.call_count,13)
        self.assertEqual([c.args[0] for c in link.preset_focus.call_args_list],
                         [400,800,400,0,400,800,400,0,400,800,400,0,400,135])
        self.assertEqual(link.light.call_count,19)
        link.light.assert_called_with(46,52)
        speak = speaker.return_value.__enter__.return_value.speak
        self.assertEqual([c.args[0] for c in speak.call_args_list],list(WELCOME_LINES))

    @patch("lamp_host.behavior.delay")
    @patch("lamp_host.panel.show.WindowsSpeaker")
    def test_welcome_stop(self, speaker, delay):
        link = self.welcome_link()
        link.stop = Mock()
        delay.side_effect = lambda *_: self.remote.stop()
        self.remote.submit("scene","welcome")
        self.wait()
        self.assertEqual(link.light.call_count,1)
        link.pose.assert_not_called()
        link.preset_focus.assert_not_called()
        speaker.return_value.__enter__.return_value.speak.assert_not_called()

    @patch("lamp_host.behavior.delay")
    @patch("lamp_host.panel.show.WindowsSpeaker")
    def test_six_shows(self, speaker, delay):
        from lamp_host.panel.performances import BEATS, SHOWS
        self.panel.rt.refresh_vision = Mock(return_value=False)
        for key, beats in BEATS.items():
            with self.subTest(scene=key):
                link = self.welcome_link()
                link.action = Mock()
                self.remote.submit("scene", key)
                self.wait()
                self.assertTrue(self.remote.result["ok"],self.remote.result)
                self.assertEqual(link.pose.call_count,len(beats))
                self.assertEqual([c.args[0] for c in link.preset_focus.call_args_list[:len(beats)]],
                                 [beat[3] for beat in beats])
                speaker.return_value.__enter__.return_value.speak.assert_called_with(SHOWS[key][2])
                if key == "study":
                    link.action.assert_called_once_with("near")
                    link.light.assert_called_with(75,48)
                elif key == "night":
                    link.action.assert_called_once_with("sleep")
                    link.light.assert_called_with(0,8)
                else:
                    link.light.assert_called_with(46,52)
                    self.assertEqual(link.preset_focus.call_args.args[0],135)

    @patch("lamp_host.behavior.delay")
    @patch("lamp_host.panel.show.WindowsSpeaker")
    def test_study_book(self, speaker, delay):
        link = self.welcome_link()
        rt = self.panel.rt
        rt.refresh_vision = Mock(return_value=True)
        rt.ctx.set_objects([dict(id="b-1",name="书",valid=True,status="stable",
                                  stable=True,x=28,y=0,z=1,size_cm=25)])
        self.remote.submit("scene","study")
        self.wait()
        self.assertTrue(self.remote.result["ok"],self.remote.result)
        self.assertEqual(rt.tracking.target.uid,"b-1")
        link.light.assert_called_with(75,48)

    @patch("lamp_host.behavior.delay")
    @patch("lamp_host.panel.show.WindowsSpeaker")
    def test_cancel_night(self, speaker, delay):
        link = self.welcome_link()
        link.stop = Mock()
        link.action = Mock()
        delay.side_effect = lambda *_: self.remote.stop()
        self.remote.submit("scene","night")
        self.wait()
        self.assertEqual(link.pose.call_count,1)
        link.light.assert_called_once()
        link.action.assert_not_called()
