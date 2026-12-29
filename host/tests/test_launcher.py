"""总启动入口的命令拼装与设备识别（不碰真串口/网络）。"""
from __future__ import annotations

import unittest
import json
import tempfile
from pathlib import Path
from unittest.mock import Mock, patch

from lamp_host import launcher
from lamp_host.launcher import Device, build_runtime_cmd, build_vision_cmd, classify_reply


class TestProfiles(unittest.TestCase):
    def test_existing_panel_notices_old_runtime_even_with_current_html(self):
        from lamp_host.panel import PANEL_VERSION
        with patch.object(launcher, "_port_open", return_value=True), \
                patch.object(launcher.http.client, "HTTPConnection") as conn, patch("builtins.print") as output:
            response = conn.return_value.getresponse.return_value
            for version, message in [("__PANEL_VERSION__", "旧版后台"), (PANEL_VERSION, "直接复用")]:
                response.read.return_value = (
                    f'<meta id="panel-token"><meta name="panel-version" content="{version}">'
                    '<a href="/viewer/">3D</a>').encode()
                self.assertTrue(launcher.existing_panel({}, no_browser=True))
                self.assertIn(message, output.call_args.args[0])

    def test_hotspot_overrides_host_only(self):
        with tempfile.TemporaryDirectory() as folder:
            base = Path(folder) / "settings.yaml"
            hotspot = Path(folder) / "settings.hotspot.yaml"
            base.write_text("device: {host: local, port: 8266}\nvoice: {mic: 4}\n", encoding="utf8")
            hotspot.write_text("device: {host: demo}\n", encoding="utf8")
            with patch.dict("os.environ", {"LAMP_CFG": str(hotspot)}):
                cfg = launcher.settings.load()
                self.assertEqual(cfg["device"], {"host": "demo", "port": 8266})
                self.assertEqual(cfg["voice"], {"mic": 4})
                self.assertEqual(cfg["_path"], str(hotspot))
                self.assertEqual(launcher.settings.load(base)["device"]["host"], "local")

    def test_independent_config_does_not_inherit(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "isolated.yaml"
            path.write_text("panel: {port: 18180}", encoding="utf8")
            cfg = launcher.settings.load(path)
            self.assertEqual(set(cfg), {"panel", "_path"})


class TestClassifyReply(unittest.TestCase):
    def test_main_controller_banner(self):
        text = "LampArm fw 0.4.0  servo=BUS ids=2..6  baud=115200  L4=17.70\n"
        self.assertEqual(classify_reply(text), "main")

    def test_lamp_board_reply(self):
        self.assertEqual(classify_reply("LAMP ERR\r\n"), "lamp")
        self.assertEqual(classify_reply("LAMP STATE 0 0\n"), "lamp")

    def test_empty_or_unrelated(self):
        self.assertEqual(classify_reply(""), "unknown")
        self.assertEqual(classify_reply("OK ver\n"), "unknown")


class TestCommandBuilders(unittest.TestCase):
    def test_one_launcher(self):
        parser = launcher.build_parser()
        for mode in ("menu", "full", "debug", "simulate", "check"):
            self.assertEqual(parser.parse_args([mode]).mode, mode)
        self.assertNotIn("旧版", launcher.MENU)
        self.assertNotIn("voice", parser.format_usage())
        self.assertNotIn("viewer", parser.format_usage())

    def test_runtime_wifi_uses_reconnecting_tcp_flag(self):
        cmd = build_runtime_cmd("py", device=Device("wifi", "192.168.1.23:8266"))
        self.assertEqual(cmd[:4], ["py", "-X", "utf8", "-m"])
        self.assertIn("--real-brain", cmd)
        self.assertIn("--wifi", cmd)
        self.assertNotIn("--serial", cmd)
        self.assertNotIn("--no-voice", cmd)
        self.assertIn("--no-voice", build_runtime_cmd("py", device=Device("wifi", "h:1"), no_voice=True))

    def test_runtime_serial_overrides_port(self):
        cmd = build_runtime_cmd("py", device=Device("serial", "COM10"))
        self.assertEqual(cmd[cmd.index("--serial") + 1], "COM10")
        self.assertNotIn("--wifi", cmd)

    def test_runtime_offline_does_not_pass_device(self):
        cmd = build_runtime_cmd("py", device=Device("serial", "COM10"), offline=True)
        self.assertIn("--offline", cmd)
        self.assertNotIn("--serial", cmd)


    def test_vision_command_writes_state_headless(self):
        cmd = build_vision_cmd("py", camera="astra", state="runs/state.json")
        self.assertIn("--no-window", cmd)
        self.assertEqual(cmd[cmd.index("--state") + 1], "runs/state.json")


class TestHotspotConfig(unittest.TestCase):
    def test_depth_overrides_keep_other_depth_settings(self):
        with tempfile.TemporaryDirectory() as folder:
            config = Path(folder)
            (config / "settings.yaml").write_text(
                "vision: {depth: {aim_top: true, max_range_cm: 120, min_points: 30}}", encoding="utf8",
            )
            hotspot = config / "settings.hotspot.yaml"
            hotspot.write_text("vision: {depth: {max_range_cm: 300}}", encoding="utf8")
            self.assertEqual(launcher.settings.load(hotspot)["vision"]["depth"],
                             {"aim_top": True, "max_range_cm": 300, "min_points": 30})


class TestFreshStartup(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.latest = Path(folder.name) / "latest_T.json"
        self.latest.write_text("old")
        self.cfg = {"_path": "config/settings.hotspot.yaml",
                    "vision": {"depth": {"calib": str(self.latest)}},
                    "calibration": {"marker_cm": 18.2, "marker_y_cm": 18.0, "phone_height_cm": 0.0}}
        self.sessions = []
        self.processes = []
        self.peak = 8
        self.cancel = False
        self.fail_depth = False
        for name, value in [
            ("settings.load", Mock(return_value=self.cfg)),
            ("_port_open", Mock(return_value=False)),
            ("_wait_port", Mock(return_value=True)),
            # 限定在 launcher，避免截获 NumPy 查询 Windows 版本时的系统子进程。
            ("subprocess", Mock(wraps=launcher.subprocess, call=self.calibrate, Popen=self.spawn)),
            ("time.sleep", Mock(side_effect=KeyboardInterrupt)),
        ]:
            p = patch("lamp_host.launcher." + name, value)
            p.start()
            self.addCleanup(p.stop)

    def calibrate(self, cmd, cwd, env):
        self.assertIn("--auto-continue", cmd)
        self.assertIn("tools.calib_marker", cmd)
        self.assertEqual(cmd[cmd.index("--marker-id")+1], "0")
        self.assertEqual(cmd[cmd.index("--marker-cm")+1], "18.2")
        self.assertEqual(cmd[cmd.index("--marker-y-cm")+1], "18.0")
        self.assertEqual(cmd[cmd.index("--phone-height-cm")+1], "0.0")
        output = Path(cmd[cmd.index("--out") + 1])
        self.assertFalse(output.exists())
        self.sessions.append(output)
        if not self.cancel:
            output.write_text(json.dumps({
                "T": [[.1,0,0,0],[0,.1,0,0],[0,0,.1,0],[0,0,0,1]],
                "residual_mm": {"mean": 5, "max": self.peak},
            }))
        return 0

    def spawn(self, cmd, cwd, env):
        proc = Mock()
        proc.poll.return_value = None
        if launcher.VISION_MODULE in cmd:
            self.assertIn("--depth", cmd)
            self.assertEqual(Path(cmd[cmd.index("--calib") + 1]), self.sessions[-1])
            if self.fail_depth:
                proc.poll.return_value = 2
            else:
                Path(cmd[cmd.index("--ready-file") + 1]).touch()
        else:
            self.assertIn(launcher.RUNTIME_MODULE, cmd)
            self.assertIn("--real-brain", cmd)
            self.assertNotIn("--no-voice", cmd)
            self.assertNotEqual(self.latest.read_text(), "old")
        self.processes.append(cmd[4])
        return proc

    def test_fresh_every_time(self):
        for _ in range(2):
            self.assertEqual(launcher.run_full(wifi=True, no_browser=True), 0)
        self.assertNotEqual(*self.sessions)
        self.assertEqual(self.processes, [launcher.VISION_MODULE, launcher.RUNTIME_MODULE] * 2)

    def test_cancel_does_not_reuse(self):
        self.cancel = True
        with self.assertRaises(launcher.LaunchError):
            launcher.run_full(wifi=True, no_browser=True)
        self.assertFalse(self.processes)
        self.assertEqual(self.latest.read_text(), "old")

    def test_phone_marker_auto_continue(self):
        import cv2
        import numpy as np
        from types import SimpleNamespace
        from tools import calib_marker
        from lamp_host.vision.depth import Intrinsics
        marker = launcher.HOST_DIR / "tools" / "calib_marker_4x4_50_id0.png"
        frame = cv2.imdecode(np.fromfile(marker, dtype=np.uint8), cv2.IMREAD_COLOR)
        detector = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50))
        corners, mid = calib_marker._detect_marker(cv2, cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY), detector, 0)
        self.assertEqual(mid, 0)
        fx = float(np.linalg.norm(corners[1] - corners[0])) * 1000 / 180
        fy = float(np.linalg.norm(corners[3] - corners[0])) * 1000 / 182
        depth = SimpleNamespace(intr=Intrinsics(550, 550, 320, 240),
                                depth_mm=np.full((480, 640), 1000, dtype=np.uint16))
        output = self.latest.with_name("new.json")
        args = ["calib_marker", "--marker-cm", "18.2", "--marker-y-cm", "18",
                "--phone-height-cm", "0", "--auto-continue", "--out", str(output),
                "--origin", "12", "-4", "--yaw", "0"]
        expected_xy = [[21.1, 5], [21.1, -13], [2.9, -13], [2.9, 5]]
        for turns in range(4):
            with self.subTest(turns=turns):
                rotated = np.ascontiguousarray(np.rot90(frame, turns))
                h, w = rotated.shape[:2]
                f_u, f_v = (fx, fy) if turns % 2 == 0 else (fy, fx)
                intr = dict(fx=f_u, fy=f_v, cx=(w - 1) / 2, cy=(h - 1) / 2)
                self.latest.write_text(json.dumps({"color_intrinsics": intr, "T": "stale"}))
                with (patch("sys.argv", args), patch("lamp_host.video.source.UvcSource") as camera,
                      patch("lamp_host.vision.depth.OpenNIDepthSource") as sensor,
                      patch.object(cv2, "imshow") as show, patch.object(cv2, "waitKey", side_effect=[32, 27]),
                      patch.object(cv2, "getWindowProperty", return_value=1),
                      patch.object(cv2, "destroyAllWindows"), patch.object(calib_marker, "_write_png")):
                    camera.return_value.read.return_value = SimpleNamespace(image=rotated)
                    sensor.return_value.read.return_value = (None, depth)
                    self.assertEqual(calib_marker.main(), 0)
                    show.assert_called_once()
                    camera.return_value.close.assert_called_once()
                    sensor.return_value.close.assert_called_once()
                result = json.loads(output.read_text(encoding="utf8"))
                self.assertEqual(result["color_intrinsics"], intr)
                self.assertEqual(result["marker"]["id"], 0)
                self.assertEqual(result["marker"]["size_xy_cm"], [18.2, 18.0])
                self.assertEqual(result["marker"]["phone_height_cm"], 0.0)
                target = np.asarray([point["desk_cm"] for point in result["points"]])
                np.testing.assert_allclose(target[:, :2], expected_xy)
                camera_pts = np.asarray([point["camera_mm"] for point in result["points"]])
                actual = np.c_[camera_pts, np.ones(4)] @ np.asarray(result["T"]).T
                np.testing.assert_allclose(actual[:, :3], target, atol=0.02)
                # 解码顺序的第一条边始终是原图上边，尽管它在相机画面中转了角度。
                px = np.asarray([point["px"] for point in result["points"]])
                self.assertEqual(tuple(np.sign(np.round((px[1] - px[0]) / f_u, 2))),
                                 [(1, 0), (0, -1), (-1, 0), (0, 1)][turns])

    def test_paper_plane_filters_background_depth(self):
        import numpy as np
        from types import SimpleNamespace
        from tools.calib_marker import _depth_planes
        from lamp_host.vision.calibrate import fit_plane, _in_convex_quad
        from lamp_host.vision.depth import Intrinsics

        depth_mm = np.full((120, 160), 1400, dtype=np.uint16)
        depth_mm[30:90, 80:110] = 1000
        frame = SimpleNamespace(depth_mm=depth_mm, intr=Intrinsics(180, 180, 80, 60))
        quad = [(35, 15), (125, 15), (125, 105), (35, 105)]
        guesses = [(np.array([0.0, 0.0, -1.0]), 1000.0)]
        planes = _depth_planes(frame, quad, np, fit_plane, _in_convex_quad,
                               flat_marker=True, guesses=guesses)
        normal, offset, rms, _, _ = next(planes)
        np.testing.assert_allclose(normal, [0, 0, -1], atol=1e-6)
        self.assertAlmostEqual(offset, 1000.0)
        self.assertAlmostEqual(rms, 0.0)

        depth_mm[:] = 1400
        self.assertEqual(list(_depth_planes(frame, quad, np, fit_plane, _in_convex_quad,
                                          flat_marker=True, guesses=guesses)), [])

    def test_invalid_fit(self):
        self.peak = 16
        with self.assertRaises(launcher.LaunchError):
            launcher.run_full(wifi=True, no_browser=True)
        self.assertFalse(self.processes)
        self.assertEqual(self.latest.read_text(), "old")

    def test_depth_failure(self):
        self.fail_depth = True
        with self.assertRaises(launcher.LaunchError):
            launcher.run_full(wifi=True, no_browser=True)
        self.assertEqual(self.processes, [launcher.VISION_MODULE])
        self.assertEqual(self.latest.read_text(), "old")


if __name__ == "__main__":
    unittest.main()
