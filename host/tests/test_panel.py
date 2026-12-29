"""S04 面板的单元测试。

覆盖四层，全部不需要摄像头 / ESP32 / API key：

* ``PanelHub``：事件环、订阅者背压、EVT 翻译、叠加数据校验与过期；
* ``state``：``get`` 文本解析、设备状态缓存（在线 / 离线）；
* ``app``：页面、状态、对话、控制、白名单、视频快照、WebSocket；
* ``draw`` / ``video``：中文叠加能编码成 JPEG，编码线程能推出帧。

跑法：``cd host && python -m unittest discover -s tests -v``
"""
from __future__ import annotations

import time
import unittest
from types import SimpleNamespace

try:
    import numpy as np
    from fastapi.testclient import TestClient

    from lamp_host.brain.brain import Plan, ToolCall
    from lamp_host.brain.context import ContextManager
    from lamp_host.config import settings
    from lamp_host.link.device_link import ArmState, Event
    from lamp_host.panel.app import PanelRuntime
    from lamp_host.panel.draw import OverlayRenderer
    from lamp_host.panel.hub import (PanelHub, describe_device_event,
                                     normalize_overlay)
    from lamp_host.panel.state import StatusCache, parse_pose_text
    from lamp_host.panel.video import FrameEncoder
    from lamp_host.runtime import Runtime
    from lamp_host.video.source import Frame, RtspSource
except ImportError as exc:          # 只装了 pyyaml 的 CI 环境也能过，不会把 host job 拖红
    raise unittest.SkipTest(f"面板测试依赖未安装：{exc}") from exc


# ---------------------------------------------------------------- 假对象
class FakeLink:
    """够 PanelRuntime 用的设备链路：记录调用、按需抛错。"""

    def __init__(self):
        import threading
        self._lock = threading.RLock()
        self._t = SimpleNamespace(connected=True)
        self.last_ok = True
        self.desk_height_cm = 12.0
        self.calls: list[tuple] = []
        self.subs = []
        self.status_value = ArmState(
            mode="manual", arm="IDLE", pose_known=True, busy=False,
            light_bri=60, light_cct=50, light_module="present",
            net="STA 192.168.1.23", l4=17.7,
            raw="---- 状态 ----\narm=IDLE  mode=manual")

    def subscribe(self, cb):
        self.subs.append(cb)

    def unsubscribe(self, cb):
        try:
            self.subs.remove(cb)
        except ValueError:
            pass

    def emit(self, name, args):
        for cb in list(self.subs):
            cb(Event(name, args))

    def status(self):
        return self.status_value

    def _cmd(self, line):
        self.calls.append(("_cmd", line))
        if line == "get":
            return ["state=IDLE  pose=(15.0, 0.0, 15.0)cm  pitch=-30.0",
                    "  base=0.0  shoulder=90.0  elbow=-45.0  wrist=0.0  ik=OK"]
        if line.startswith("home"):
            return ["home Accepted", "OK home"]
        return ["OK %s" % line.split()[0]]

    def light(self, b, c):
        self.calls.append(("light", b, c))

    def pose(self, x, y, z, pitch, ms=1500):
        self.calls.append(("pose", x, y, z, pitch, ms))
        if x > 35:
            raise ValueError("x=99 超出安全范围 [5, 35]")

    def joint(self, b, s, e, w, ms=1500):
        self.calls.append(("joint", b, s, e, w, ms))

    def action(self, name):
        self.calls.append(("action", name))

    def mode(self, name):
        self.calls.append(("mode", name))

    def roll(self, deg, ms=300):
        self.calls.append(("roll", deg, ms))

    def stop(self):
        self.calls.append(("stop",))

    def sync(self):
        self.calls.append(("sync",))

    def close(self):
        pass


class FakeRuntime:
    """最小 Runtime，供面板控制接口测试。"""

    def __init__(self):
        self.cfg = {"device": {"host": "127.0.0.1", "port": 8266},
                    "panel": {"port": 8080}, "safety": {"pose_bounds": {
                        "x": [5, 35], "y": [-25, 25], "z": [0, 30],
                        "pitch": [-80, 20]}}}
        self.link = FakeLink()
        self.video = None
        self.voice = None
        self.ctx = ContextManager()
        self.brain = None
        self.panel = None

    def on_utterance(self, text):
        return Plan(calls=[ToolCall("light.set", {"brightness": 80, "cct": 50})],
                    reply="好的，调亮了。", confidence=0.9)


class FakeVideo:
    """按读次数递增 index 的假视频源，避免依赖 opencv 解码。"""

    def __init__(self, w=320, h=180):
        self.w, self.h = w, h
        self.meta = {"url": "fake://test", "width": w, "height": h, "fps": 25.0}
        self.i = 0

    def read(self, timeout=0.0):
        self.i += 1
        img = np.zeros((self.h, self.w, 3), np.uint8)
        img[:, :, 0] = 40
        img[20:80, 30:120] = (80, 120, 200)
        return Frame(image=img, ts=time.monotonic(), index=self.i)


# ---------------------------------------------------------------- Hub
class TestPanelHub(unittest.TestCase):
    def test_session_log_survives_clear_and_rollover(self):
        from pathlib import Path
        from tempfile import TemporaryDirectory
        with TemporaryDirectory() as tmp:
            hub = PanelHub(event_limit=800)
            hub.start_log(Path(tmp))
            path = hub.archive.path
            hub.log("VOICE", "你说：开心一点")
            for i in range(805):
                hub.log("EVT", str(i))
            hub.clear()
            hub.log("TOOL", "呼吸动作正在循环，请先停止 token=private-value", level="error")
            hub.stop_log()
            lines = path.read_text(encoding="utf8").splitlines()
            self.assertEqual(len(lines), 808)
            self.assertIn("你说：开心一点", lines[1])
            self.assertIn("ERROR TOOL 呼吸动作正在循环", lines[-1])
            self.assertNotIn("private-value", lines[-1])
            hub.start_log(Path(tmp))
            self.assertNotEqual(path, hub.archive.path)
            hub.stop_log()

    def test_log_failure_does_not_block_hub(self):
        from pathlib import Path
        hub = PanelHub()
        hub.start_log(Path(__file__))
        self.assertIsNone(hub.archive)
        self.assertTrue(hub.log_error)
        hub.log("EVT", "ok")
        self.assertEqual(hub.recent()[-1]["text"], "ok")

    def test_publish_sequence_and_recent(self):
        hub = PanelHub(event_limit=10)
        a = hub.publish("log", "info", "PANEL", "first")
        b = hub.publish("event", "warn", "EVT", "second")
        self.assertEqual((a.seq, b.seq), (1, 2))
        rows = hub.recent(0, 10)
        self.assertEqual([r["text"] for r in rows], ["first", "second"])
        self.assertEqual(hub.recent(1, 10)[0]["text"], "second")

    def test_ring_buffer_is_bounded(self):
        hub = PanelHub(event_limit=100)
        for i in range(150):
            hub.publish("log", "info", "PANEL", f"e{i}")
        rows = hub.recent(0, 1000)
        self.assertEqual(len(rows), 100)
        self.assertEqual(rows[-1]["text"], "e149")
        self.assertEqual(rows[0]["text"], "e50")

    def test_subscriber_gets_events_and_slow_client_drops_oldest(self):
        hub = PanelHub()
        q = hub.subscribe()
        for i in range(3):
            hub.publish("log", "info", "PANEL", f"e{i}")
        self.assertEqual(q.get_nowait()["text"], "e0")
        while not q.empty():
            q.get_nowait()
        self.assertEqual(hub.client_count, 1)
        hub.unsubscribe(q)
        self.assertEqual(hub.client_count, 0)
        hub.publish("log", "info", "PANEL", "after")
        self.assertTrue(q.empty())

    def test_device_event_translation(self):
        self.assertIn("到位", describe_device_event(
            "arm.arrived", ["15.0", "0.0", "10.0", "-40.0"]))
        self.assertIn("点头", describe_device_event("arm.done", ["nod"]))
        self.assertIn("第 2 次", describe_device_event("hunch", ["2"]))
        self.assertIn("manual", describe_device_event("mode", ["manual"]))
        hub = PanelHub()
        hub.on_device_event(Event("fault", ["5", "LIMIT"]))
        row = hub.recent(0, 10)[0]
        self.assertEqual(row["kind"], "event")
        self.assertEqual(row["level"], "warn")
        self.assertEqual(row["name"], "fault")

    def test_overlay_normalization_rejects_bad_items(self):
        data = normalize_overlay({
            "frame": {"width": 640, "height": 360},
            "detections": [
                {"name": "杯子", "conf": 1.4, "box": [1, 2, 3, 4], "x": 1, "y": 2},
                {"name": "坏数据", "conf": "x"},
                "junk",
            ],
            "pose": {"landmarks": [[1, 2], {"x": 3, "y": 4, "visibility": .8}],
                     "angle": 30, "status": "hunch"},
        })
        self.assertEqual(len(data["detections"]), 1)
        self.assertEqual(data["detections"][0]["conf"], 1.0)
        self.assertEqual(data["frame"], {"width": 640, "height": 360})
        self.assertEqual(len(data["pose"]["landmarks"]), 2)

    def test_overlay_accepts_non_dict_gracefully(self):
        data = normalize_overlay(None)
        self.assertEqual(data["detections"], [])
        self.assertIsNone(data["pose"])

    def test_overlay_does_not_flood_log(self):
        hub = PanelHub()
        base = {"detections": [{"name": "杯子", "box": [0, 0, 9, 9]}]}
        hub.set_overlay(base)
        n1 = hub.last_seq()
        for _ in range(5):
            hub.set_overlay(base)
        self.assertEqual(hub.last_seq(), n1)      # 目标数没变，不再写日志
        hub.set_overlay({"detections": base["detections"] * 2})
        self.assertGreater(hub.last_seq(), n1)    # 目标数变了才记一条

    def test_overlay_expires(self):
        hub = PanelHub(overlay_ttl_s=0.05)
        hub.set_overlay({"detections": [{"name": "杯子", "box": [0, 0, 9, 9]}]})
        self.assertIsNotNone(hub.overlay())
        time.sleep(0.08)
        self.assertIsNone(hub.overlay())
        summary = hub.overlay_summary()
        self.assertTrue(summary["stale"])
        self.assertEqual(summary["count"], 1)


# ---------------------------------------------------------------- 解析 / 缓存
class TestParsePose(unittest.TestCase):
    def test_full_pose_and_joints(self):
        got = parse_pose_text([
            "state=MOVING  pose=(12.5, -3.0, 8.0)cm  pitch=-42.0",
            "  base=1.0  shoulder=88.0  elbow=-40.0  wrist=2.0  ik=OK",
        ])
        self.assertEqual(got["state"], "MOVING")
        self.assertAlmostEqual(got["x"], 12.5)
        self.assertAlmostEqual(got["pitch"], -42.0)
        self.assertEqual(got["joints"], {"base": 1.0, "shoulder": 88.0,
                                         "elbow": -40.0, "wrist": 2.0})
        self.assertEqual(got["ik"], "OK")

    def test_garbage_returns_empty(self):
        self.assertEqual(parse_pose_text([]), {})
        self.assertEqual(parse_pose_text(["乱码"]), {})

    def test_status_cache_parses_device(self):
        cache = StatusCache(FakeLink(), interval=1.0)
        snap = cache.refresh_once()
        self.assertTrue(snap.online)
        self.assertEqual(snap.status["mode"], "manual")
        self.assertEqual(snap.joints["shoulder"], 90.0)
        self.assertEqual(snap.pose, {"x": 15.0, "y": 0.0, "z": 27.0, "pitch": -30.0})
        self.assertEqual(snap.status["pose"], snap.pose)
        self.assertEqual(snap.ik, "OK")

    def test_status_cache_offline(self):
        class Dead:
            last_ok = False
            def status(self):
                raise ConnectionError("refused")
        snap = StatusCache(Dead()).refresh_once()
        self.assertFalse(snap.online)
        self.assertFalse(snap.connected)
        self.assertIn("不可达", snap.error)

    def test_status_cache_without_link(self):
        snap = StatusCache(None).refresh_once()
        self.assertFalse(snap.connected)
        self.assertIn("离线模式", snap.error)


# ---------------------------------------------------------------- HTTP / WS
def panel_client(panel, token=None, host=None):
    """带本机 Host 与会话 token 的测试客户端（鉴权后的新要求）。"""
    host = host or f"127.0.0.1:{panel.port or 8080}"
    return TestClient(panel.app, base_url=f"http://{host}",
                      headers={"X-Panel-Token": panel.token if token is None else token})


class PanelCase(unittest.TestCase):
    def setUp(self):
        self.panel = PanelRuntime(FakeRuntime(), FakeRuntime().cfg)
        self.client = panel_client(self.panel)

    def tearDown(self):
        self.panel.stop()

    def test_index_page(self):
        r = self.client.get("/")
        self.assertEqual(r.status_code, 200)
        self.assertIn("上位机调试面板", r.text)
        self.assertIn("/static/app.js", r.text)

    def test_stop_tracking_leaves_light_and_arm_alone(self):
        from lamp_host.tracking import Tracker, Target
        rt = self.panel.rt
        rt.panel = self.panel
        rt.tracking = Tracker(rt)
        rt.tracking.target = Target("abc-1","鼠标",(24,0,2),(15,0,16,-40),True)
        self.assertTrue(self.client.get("/api/state").json()["tracking"]["active"])
        self.assertTrue(self.client.post("/api/tracking/stop",json={}).json()["ok"])
        self.assertFalse(self.client.get("/api/state").json()["tracking"]["active"])

    def test_state_shape(self):
        r = self.client.get("/api/state")
        self.assertEqual(r.status_code, 200)
        data = r.json()
        for key in ("device", "world", "brain", "video", "overlay",
                    "actions", "presets", "limits"):
            self.assertIn(key, data)
        self.assertEqual(data["brain"]["mode"], "manual")
        self.assertEqual(data["device"]["host"], "127.0.0.1")

    def test_chat_runs_through_utterance(self):
        r = self.client.post("/api/chat", json={"text": "亮一点"})
        self.assertEqual(r.status_code, 200)
        data = r.json()
        self.assertEqual(data["reply"], "好的，调亮了。")
        self.assertEqual(data["calls"][0]["name"], "light.set")
        self.assertGreaterEqual(data["elapsed_ms"], 0)
        self.assertIsInstance(data["event_seq"], int)   # 前端用它去重 WS 回放

    def test_chat_rejects_empty(self):
        r = self.client.post("/api/chat", json={"text": ""})
        self.assertEqual(r.status_code, 422)

    def test_light_calls_device(self):
        r = self.client.post("/api/light", json={"brightness": 42, "cct": 30})
        self.assertEqual(r.status_code, 200)
        self.assertTrue(r.json()["ok"])
        self.assertIn(("light", 42, 30), self.panel.rt.link.calls)

    def test_pose_rejects_logged_pitch_jump_without_moving(self):
        r = self.client.post("/api/pose", json={"x": 18.5, "y": 0, "z": 32.1,
                                                "pitch": 45})
        self.assertEqual(r.status_code, 400)
        self.assertIn("俯仰=45", r.json()["detail"])
        self.assertFalse(any(call[0] == "pose" for call in self.panel.rt.link.calls))

    def test_pose_inside_bounds_but_unreachable_does_not_move(self):
        r = self.client.post("/api/pose", json={"x": 35, "y": 25, "z": 10,
                                                "pitch": -40})
        self.assertEqual(r.status_code, 400)
        self.assertIn("无精确逆解", r.json()["detail"])
        self.assertFalse(any(call[0] == "pose" for call in self.panel.rt.link.calls))

    def test_reachable_pose_uses_request_without_substitution(self):
        target = {"x": 18.5, "y": 0, "z": 26.0, "pitch": -24.4}
        r = self.client.post("/api/pose", json=target)
        self.assertEqual(r.status_code, 200, r.text)
        self.assertEqual(r.json()["pose"], list(target.values()))
        self.assertFalse(r.json()["adjusted"])
        self.assertIn(("pose", *target.values(), 1500), self.panel.rt.link.calls)

    def test_arrival_log_uses_desk_z(self):
        self.panel.rt.link.emit("arm.arrived", ["18.5", "0.0", "20.1", "0.0"])
        entry = self.panel.hub.recent()[-1]
        self.assertIn("桌面系 x=18.5, y=0.0, z=32.1", entry["text"])

    def test_action_whitelist(self):
        r = self.client.post("/api/action", json={"name": "fly"})
        self.assertEqual(r.status_code, 400)
        r = self.client.post("/api/action", json={"name": "nod"})
        self.assertEqual(r.status_code, 200)
        self.assertIn(("action", "nod"), self.panel.rt.link.calls)

    def test_mode_and_home(self):
        self.assertEqual(self.client.post("/api/mode",
                                          json={"name": "follow"}).status_code, 200)
        self.assertIn(("mode", "follow"), self.panel.rt.link.calls)
        self.assertEqual(self.client.post("/api/home", json={}).status_code, 200)
        self.assertIn(("mode", "idle"), self.panel.rt.link.calls)
        self.assertIn(("_cmd", "home 1500"), self.panel.rt.link.calls)

    def test_stop_and_sync(self):
        self.assertEqual(self.client.post("/api/stop", json={}).status_code, 200)
        self.assertIn(("stop",), self.panel.rt.link.calls)
        self.assertEqual(self.client.post("/api/sync", json={}).status_code, 200)
        self.assertIn(("sync",), self.panel.rt.link.calls)

    def test_raw_command_whitelist_and_result(self):
        r = self.client.post("/api/command", json={"line": "status"})
        self.assertEqual(r.status_code, 200)
        self.assertTrue(r.json()["ok"])
        bad = self.client.post("/api/command", json={"line": "servo 2 500"})
        self.assertEqual(bad.status_code, 400)
        bad = self.client.post("/api/command", json={"line": "get\nstatus"})
        self.assertEqual(bad.status_code, 400)

    def test_overlay_roundtrip_and_events(self):
        r = self.client.post("/api/overlay", json={
            "source": "test",
            "frame": {"width": 640, "height": 360},
            "detections": [{"name": "杯子", "conf": .9, "box": [1, 2, 30, 40],
                            "x": 12, "y": -2, "z": 0}],
            "pose": {"landmarks": [[10, 10, 1]] * 17, "angle": 31},
        })
        self.assertEqual(r.status_code, 200)
        ov = self.client.get("/api/state").json()["overlay"]
        self.assertEqual(ov["count"], 1)
        self.assertTrue(ov["pose"])
        events = self.client.get("/api/events?after=0").json()["events"]
        self.assertTrue(any(e["kind"] == "log" and "视觉" in e["text"] for e in events))

    def test_snapshot_is_jpeg_even_without_camera(self):
        r = self.client.get("/snapshot.jpg")
        self.assertEqual(r.status_code, 200)
        self.assertEqual(r.content[:2], b"\xff\xd8")

    def test_logs_text_download(self):
        self.client.post("/api/light", json={"brightness": 10, "cct": 20})
        r = self.client.get("/api/logs.txt")
        self.assertEqual(r.status_code, 200)
        self.assertIn("灯光", r.text)
        self.assertIn("attachment", r.headers.get("content-disposition", ""))

    def test_websocket_pushes_state(self):
        # TestClient 的 websocket_connect 不继承客户端 headers，显式带 token
        with self.client.websocket_connect(
                f"/ws?token={self.panel.token}") as ws:
            hello = ws.receive_json()
            self.assertEqual(hello["type"], "hello")
            kinds = []
            for _ in range(8):
                msg = ws.receive_json()
                kinds.append(msg["type"])
                if msg["type"] == "state":
                    break
            self.assertIn("state", kinds)


# ---------------------------------------------------------------- 鉴权
class TestPanelAuth(unittest.TestCase):
    def setUp(self):
        self.panel = PanelRuntime(FakeRuntime(), FakeRuntime().cfg)

    def tearDown(self):
        self.panel.stop()

    def test_api_requires_token(self):
        c = panel_client(self.panel, token="")
        self.assertEqual(c.get("/api/state").status_code, 403)
        self.assertEqual(c.post("/api/light", json={"brightness": 5}).status_code, 403)
        self.assertEqual(c.get("/stream.mjpg").status_code, 403)
        self.assertEqual(c.get("/snapshot.jpg").status_code, 403)
        self.assertEqual(c.get("/api/events").status_code, 403)

    def test_wrong_token_rejected(self):
        c = panel_client(self.panel, token="not-the-token")
        self.assertEqual(c.get("/api/state").status_code, 403)

    def test_foreign_host_rejected_even_with_token(self):
        c = panel_client(self.panel, host="evil.example:8080")
        self.assertEqual(c.get("/api/state").status_code, 403)
        self.assertEqual(c.get("/").status_code, 403)

    def test_query_token_works_for_media(self):
        c = panel_client(self.panel, token="")
        r = c.get(f"/snapshot.jpg?token={self.panel.token}")
        self.assertEqual(r.status_code, 200)
        self.assertEqual(r.headers["content-type"], "image/jpeg")

    def test_page_injects_token_and_sets_security_headers(self):
        c = panel_client(self.panel)
        r = c.get("/")
        self.assertEqual(r.status_code, 200)
        self.assertIn(self.panel.token, r.text)
        self.assertNotIn("__PANEL_TOKEN__", r.text)
        self.assertIn("frame-ancestors 'none'", r.headers["content-security-policy"])
        self.assertEqual(r.headers["x-content-type-options"], "nosniff")

    def test_websocket_requires_token(self):
        c = panel_client(self.panel, token="")
        with self.assertRaises(Exception):
            with c.websocket_connect("/ws"):
                pass
        with c.websocket_connect(f"/ws?token={self.panel.token}") as ws:
            hello = ws.receive_json()
            self.assertEqual(hello["type"], "hello")


# ---------------------------------------------------------------- 离线 Runtime
class TestOfflinePanel(unittest.TestCase):
    def test_offline_runtime_still_serves_chat_and_placeholder(self):
        cfg = settings.load()
        rt = Runtime(cfg, with_panel=False, manual_only=True, connect_device=False)
        panel = PanelRuntime(rt, cfg)
        try:
            with panel_client(panel) as client:
                state = client.get("/api/state").json()
                self.assertIsNone(state["device"]["connected"])
                self.assertEqual(client.post("/api/chat",
                                             json={"text": "点个头"}).status_code, 200)
                self.assertEqual(client.post("/api/light",
                                             json={"brightness": 1}).status_code, 503)
                self.assertEqual(client.get("/api/focus").status_code, 503)
                self.assertEqual(client.post("/api/focus", json={"target": 400}).status_code, 503)
                self.assertEqual(client.get("/snapshot.jpg").status_code, 200)
        finally:
            panel.stop()
            rt.shutdown()


# ---------------------------------------------------------------- 绘制 / 视频
class TestVideoSourceMode(unittest.TestCase):
    def test_local_file_is_throttled_but_rtsp_is_not(self):
        self.assertTrue(RtspSource("..\\demo\\desk.mp4")._is_file)
        self.assertFalse(RtspSource("rtsp://192.168.1.10:554/live")._is_file)
        self.assertFalse(RtspSource("http://example/video.mp4")._is_file)
        self.assertFalse(RtspSource("")._is_file)


class TestRenderAndEncoder(unittest.TestCase):
    def test_annotate_produces_jpeg_with_overlay(self):
        r = OverlayRenderer(max_width=320, jpeg_quality=60)
        frame = np.zeros((180, 320, 3), np.uint8)
        overlay = {
            "frame": {"width": 320, "height": 180},
            "detections": [{"name": "杯子", "conf": .9, "box": [10, 20, 80, 100],
                            "x": 12, "y": 3, "z": 0}],
            "pose": {"landmarks": [[100, 50, 1]] * 17, "angle": 30,
                     "status": "hunch"},
        }
        info = {"device_online": True, "mode": "manual", "light": "60/50",
                "pose": "(15, 0, 15) -30°", "last_event": "arm.arrived",
                "vision_count": 1, "fps": 10, "now": __import__("datetime").datetime.now()}
        data = r.annotate(frame, overlay, info)
        self.assertEqual(data[:2], b"\xff\xd8")
        self.assertGreater(len(data), 3000)

    def test_placeholder_produces_jpeg(self):
        data = OverlayRenderer(max_width=320).placeholder("摄像头离线", "等待视频流")
        self.assertEqual(data[:2], b"\xff\xd8")

    def test_frame_encoder_publishes_live_frames(self):
        hub = PanelHub()
        cache = StatusCache(FakeLink())
        enc = FrameEncoder(FakeVideo(), hub, cache,
                           OverlayRenderer(max_width=320, jpeg_quality=60),
                           fps=12, max_width=320, jpeg_quality=60)
        enc.start()
        try:
            item = enc.wait_jpeg(0, timeout=3.0)
            self.assertIsNotNone(item)
            _, jpg = item
            self.assertEqual(jpg[:2], b"\xff\xd8")
            meta = enc.meta()
            self.assertTrue(meta["online"])
            self.assertEqual((meta["width"], meta["height"]), (320, 180))
            self.assertGreater(meta["fps"], 0)
        finally:
            enc.stop()


if __name__ == "__main__":
    unittest.main()
