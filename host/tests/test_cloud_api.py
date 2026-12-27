"""云端接口的「真发请求」测试：本地起一个 HTTP 服务端，验证我们发出去的到底是什么。

不联网、不需要任何 key，但走的是真实的 urllib 请求路径——不是 mock 掉函数，
所以能抓到 URL、Header、Body 里任何一处写错。

跑：``python -m unittest discover -s tests -v``
"""
from __future__ import annotations

import json
import threading
import unittest
from http.server import BaseHTTPRequestHandler, HTTPServer
from urllib.parse import urlsplit
from urllib.request import Request, urlopen
from unittest.mock import patch

from lamp_host.brain.llm import BrainUnavailable, DashScopeClient
from lamp_host.runtime import Runtime
from lamp_host.voice.paraformer import open_websocket


class _Mock(BaseHTTPRequestHandler):
    """一个记录请求、按路径返回不同内容的小服务端。"""

    requests: list[dict] = []
    routes: dict[str, tuple[int, str, bytes]] = {}

    def do_GET(self) -> None:  # noqa: N802
        self._handle()

    def do_POST(self) -> None:  # noqa: N802
        self._handle()

    def _handle(self) -> None:
        length = int(self.headers.get("Content-Length") or 0)
        raw = self.rfile.read(length) if length else b""
        path = self.path.split("?")[0]
        _Mock.requests.append({
            "method": self.command, "path": path, "query": self.path,
            "headers": {k.lower(): v for k, v in self.headers.items()},
            "body": raw,
        })
        status, ctype, payload = _Mock.routes.get(
            path, (200, "application/json", b'{"ok":true}'))
        self.send_response(status)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(payload)))
        self.end_headers()
        self.wfile.write(payload)

    def log_message(self, *args) -> None:   # 别把测试输出刷满
        pass


class MockServerCase(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        cls.server = HTTPServer(("127.0.0.1", 0), _Mock)
        cls.port = cls.server.server_address[1]
        cls.base = f"http://127.0.0.1:{cls.port}"
        cls.thread = threading.Thread(target=cls.server.serve_forever, daemon=True)
        cls.thread.start()

    @classmethod
    def tearDownClass(cls) -> None:
        cls.server.shutdown()
        cls.server.server_close()

    def setUp(self) -> None:
        _Mock.requests.clear()
        _Mock.routes.clear()
        self.enterContext(patch("lamp_host.brain.llm.cloud_open", self._open_loopback))

    def _open_loopback(self, request, timeout):
        parts = urlsplit(request.full_url)
        path = parts.path.removeprefix("/compatible-mode")
        url = self.base + path + ("?" + parts.query if parts.query else "")
        return urlopen(Request(url, data=request.data, headers=dict(request.header_items()),
                               method=request.get_method()), timeout=timeout)


# ---------------------------------------------------------------- LLM

class TestLlmHttp(MockServerCase):
    def test_structured_decision_over_http(self):
        body = dict(speech="你好", actions=[], feedback="none")
        data = dict(choices=[dict(message=dict(content=json.dumps(body)))],
                    usage=dict(total_tokens=123))
        _Mock.routes["/v1/chat/completions"] = (200, "application/json", json.dumps(data).encode())
        for thinking in (None, False):
            with self.subTest(thinking=thinking):
                cfg = {"brain": dict(api_key="test-only", enable_thinking=thinking)}
                rt = Runtime(cfg, with_panel=False, manual_only=False, connect_device=False)
                plan = rt.on_utterance("点个头")
                self.assertEqual(plan.reply, "你好")
                self.assertEqual(plan.calls, [])
                req = _Mock.requests[-1]
                self.assertEqual(req["method"], "POST")
                self.assertEqual(req["headers"]["authorization"], "Bearer test-only")
                payload = json.loads(req["body"])
                self.assertTrue(payload["response_format"]["json_schema"]["strict"])
                self.assertNotIn("tool_choice", payload)
                self.assertEqual(payload.get("enable_thinking"), thinking)
                self.assertEqual(rt.brain.primary.last_usage, data["usage"])

    def test_http_error_does_not_trigger_local_action(self):
        _Mock.routes["/v1/chat/completions"] = (503, "text/plain", b"unavailable")
        rt = Runtime({"brain": {"api_key": "test-only"}}, False, False, False)
        plan = rt.on_utterance("亮一点")
        self.assertEqual(plan.calls, [])
        self.assertIn("503", plan.reply)
        self.assertTrue(rt.brain.degraded)

    def test_missing_key_fails_before_network(self):
        with patch.dict("os.environ", {"DASHSCOPE_API_KEY": ""}), \
                patch("lamp_host.brain.llm.local_key", return_value=""):
            with self.assertRaises(BrainUnavailable):
                DashScopeClient()._post({})
        self.assertEqual(_Mock.requests, [])


class TestAliyunOnly(unittest.TestCase):
    def test_reject_non_alibaba_destinations(self):
        with self.assertRaises(ValueError):
            DashScopeClient({"provider": "openai"})
        with self.assertRaises(ValueError):
            DashScopeClient({"base_url": "https://dashscope.aliyuncs.com.example.com/compatible-mode/v1"})
        with self.assertRaises(ValueError):
            open_websocket(None, "wss://example.com/api-ws/v1/inference", "fake")

    def test_ali_cloud_business_space_is_allowed(self):
        base = "https://workspace.cn-beijing.maas.aliyuncs.com/compatible-mode/v1"
        self.assertEqual(DashScopeClient({"base_url": base}).endpoint, base + "/chat/completions")
