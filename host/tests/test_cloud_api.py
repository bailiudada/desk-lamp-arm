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

from lamp_host.brain.llm import BrainUnavailable, DashScopeBrain, FallbackBrain
from lamp_host.brain.brain import StubBrain
from lamp_host.brain.context import ContextManager
from lamp_host.voice.nls import NlsClient, NlsError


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
        self.enterContext(patch("lamp_host.voice.nls.cloud_open", self._open_loopback))

    def _open_loopback(self, request, timeout):
        parts = urlsplit(request.full_url)
        path = parts.path.removeprefix("/compatible-mode")
        url = self.base + path + ("?" + parts.query if parts.query else "")
        return urlopen(Request(url, data=request.data, headers=dict(request.header_items()),
                               method=request.get_method()), timeout=timeout)


# ---------------------------------------------------------------- LLM

class TestLlmHttp(MockServerCase):
    def test_lamp_tool_selection_only_for_clear_requests(self):
        brain = self._brain()
        with patch.object(brain, "_post", return_value={
            "choices": [{"message": {"content": "light_set(brightness=30)"}}]
        }) as post:
            for text, name in [("调亮一点", "light_set"), ("调到百分之四十", "light_set"),
                               ("换成暖光", "light_preset"), ("专注阅读，灯光调亮一点", "light_preset"),
                               ("别换成暖光", None), ("怎么调亮一点？", None),
                               ("照一下书", None), ("你好", None)]:
                with self.subTest(text=text):
                    plan = brain.handle(text, ContextManager().snapshot(text))
                    choice = post.call_args.args[0]["tool_choice"]
                    expected = {"type": "function", "function": {"name": name}} if name else "auto"
                    self.assertEqual(choice, expected)
                    self.assertFalse(plan.calls)  # 模型正文里的函数名不能执行

    def _brain(self) -> DashScopeBrain:
        return DashScopeBrain({"api_key": "sk-test",
                               "model": "qwen-plus", "temperature": 0.3,
                               "timeout_s": 5.0})

    def test_request_shape_and_tool_call_parsing(self):
        _Mock.routes["/v1/chat/completions"] = (200, "application/json", json.dumps({
            "choices": [{"message": {
                "content": "好，换成暖光。",
                "tool_calls": [{"id": "call_1", "type": "function",
                                "function": {"name": "light_preset",
                                             "arguments": '{"name": "warm"}'}}],
            }}],
            "usage": {"prompt_tokens": 120, "completion_tokens": 8, "total_tokens": 128},
        }).encode())

        cm = ContextManager()
        cm.note_utterance("太冷了，换暖光")
        plan = self._brain().handle("太冷了，换暖光", cm.snapshot("太冷了，换暖光"))

        req = _Mock.requests[0]
        self.assertEqual(req["path"], "/v1/chat/completions")
        self.assertEqual(req["headers"]["authorization"], "Bearer sk-test")
        body = json.loads(req["body"])
        self.assertEqual(body["model"], "qwen-plus")
        self.assertAlmostEqual(body["temperature"], 0.3)
        self.assertTrue(any(t["function"]["name"] == "light_preset" for t in body["tools"]))
        self.assertEqual(body["messages"][0]["role"], "system")
        self.assertIn("硬规则", body["messages"][0]["content"])

        self.assertEqual(plan.calls[0].name, "light.preset")     # 下划线还原成点号
        self.assertEqual(plan.calls[0].args["name"], "warm")
        self.assertEqual(plan.reply, "好，换成暖光。")

    def test_usage_captured(self):
        _Mock.routes["/v1/chat/completions"] = (200, "application/json", json.dumps({
            "choices": [{"message": {"content": "嗯"}}],
            "usage": {"total_tokens": 77},
        }).encode())
        brain = self._brain()
        brain.handle("嗯", ContextManager().snapshot("嗯"))
        self.assertEqual(brain.last_usage["total_tokens"], 77)

    def test_bad_arguments_do_not_crash(self):
        _Mock.routes["/v1/chat/completions"] = (200, "application/json", json.dumps({
            "choices": [{"message": {"content": "",
                                     "tool_calls": [{"function": {"name": "arm_home",
                                                                  "arguments": "{坏"}}]}}],
        }).encode())
        plan = self._brain().handle("回位", ContextManager().snapshot("回位"))
        self.assertEqual(plan.calls[0].name, "arm.home")
        self.assertEqual(plan.calls[0].args, {})

    def test_enable_thinking_is_forwarded_when_configured(self):
        _Mock.routes["/v1/chat/completions"] = (200, "application/json", json.dumps({
            "choices": [{"message": {"content": "好"}}],
        }).encode())
        brain = DashScopeBrain({"api_key": "sk-test", "enable_thinking": False})
        brain.handle("亮一点", ContextManager().snapshot("亮一点"))
        sent = json.loads(_Mock.requests[-1]["body"])
        self.assertIs(sent["enable_thinking"], False)

    def test_enable_thinking_absent_by_default(self):
        _Mock.routes["/v1/chat/completions"] = (200, "application/json", json.dumps({
            "choices": [{"message": {"content": "好"}}],
        }).encode())
        self._brain().handle("亮一点", ContextManager().snapshot("亮一点"))
        self.assertNotIn("enable_thinking", json.loads(_Mock.requests[-1]["body"]))

    def test_http_error_raises_unavailable_with_detail(self):
        _Mock.routes["/v1/chat/completions"] = (401, "application/json", json.dumps({
            "error": {"code": "InvalidApiKey", "message": "Invalid API-key provided."},
        }).encode())
        with self.assertRaises(BrainUnavailable) as ctx:
            self._brain().handle("开灯", ContextManager().snapshot("开灯"))
        self.assertEqual(ctx.exception.status, 401)
        self.assertIn("InvalidApiKey", str(ctx.exception))

    def test_missing_key_fails_fast_without_network(self):
        brain = DashScopeBrain({"api_key": ""})
        brain._key = ""                       # 屏蔽环境变量，模拟没配 key
        self.enterContext(patch("lamp_host.brain.llm.local_key", return_value=""))
        with self.assertRaises(BrainUnavailable) as ctx:
            brain.handle("开灯", ContextManager().snapshot("开灯"))
        self.assertIn("API key", str(ctx.exception))
        self.assertEqual(_Mock.requests, [])  # 一个请求都不该发出去

    def test_fallback_degrades_to_stub_after_one_failure(self):
        _Mock.routes["/v1/chat/completions"] = (500, "application/json", b'{"error":{}}')
        fb = FallbackBrain(self._brain(), StubBrain())
        plan = fb.handle("亮一点", ContextManager().snapshot("亮一点"))
        self.assertTrue(fb.degraded)
        self.assertEqual(plan.calls[0].name, "light.set")
        n = len(_Mock.requests)
        fb.handle("暗一点", ContextManager().snapshot("暗一点"))
        self.assertEqual(len(_Mock.requests), n)   # 降级后不再打云端


# ---------------------------------------------------------------- NLS

class TestNlsHttp(MockServerCase):
    def _client(self) -> NlsClient:
        c = NlsClient({"appkey": "APPKEY_TEST",
                       "access_key_id": "id", "access_key_secret": "secret"})
        c.token.get = lambda: "fake-token"      # 跳过 CreateToken，单独测 ASR/TTS
        return c

    def test_asr_posts_raw_pcm_with_token_header(self):
        _Mock.routes["/stream/v1/asr"] = (200, "application/json", json.dumps({
            "task_id": "t1", "result": "把灯调暖一点", "status": 20000000,
            "message": "SUCCESS",
        }).encode())
        text = self._client().asr(b"\x01\x02" * 1600)
        req = _Mock.requests[0]
        self.assertEqual(req["headers"]["x-nls-token"], "fake-token")
        self.assertEqual(req["headers"]["content-type"], "application/octet-stream")
        self.assertIn("appkey=APPKEY_TEST", req["query"])
        self.assertIn("sample_rate=16000", req["query"])
        self.assertEqual(req["body"], b"\x01\x02" * 1600)
        self.assertEqual(text, "把灯调暖一点")

    def test_asr_status_not_success_raises(self):
        _Mock.routes["/stream/v1/asr"] = (200, "application/json", json.dumps({
            "status": 40000001, "message": "ERROR_GATEWAY",
        }).encode())
        with self.assertRaises(NlsError) as ctx:
            self._client().asr(b"\x00\x00" * 800)
        self.assertIn("40000001", str(ctx.exception))

    def test_tts_returns_audio_bytes(self):
        wav = b"RIFF" + b"\x00" * 40
        _Mock.routes["/stream/v1/tts"] = (200, "audio/x-wav", wav)
        data = self._client().tts("好的")
        body = json.loads(_Mock.requests[0]["body"])
        self.assertEqual(body["appkey"], "APPKEY_TEST")
        self.assertEqual(body["text"], "好的")
        self.assertEqual(body["format"], "wav")
        self.assertEqual(data, wav)

    def test_tts_json_error_is_raised_not_played(self):
        _Mock.routes["/stream/v1/tts"] = (200, "application/json",
                                          json.dumps({"status": 40000000,
                                                      "message": "TTS_ERROR"}).encode())
        with self.assertRaises(NlsError):
            self._client().tts("好的")


class TestNlsTokenSignature(unittest.TestCase):
    """CreateToken 的签名逻辑不联网也能验：同样的输入必须得到同样的签名。"""

    def test_signature_is_deterministic_and_well_formed(self):
        from lamp_host.voice.nls import NlsToken

        t = NlsToken("ak", "sk")
        params = {"AccessKeyId": "ak", "Action": "CreateToken", "Format": "JSON",
                  "RegionId": "cn-shanghai", "SignatureMethod": "HMAC-SHA1",
                  "SignatureNonce": "abc", "SignatureVersion": "1.0",
                  "Timestamp": "2026-12-05T10:00:00Z", "Version": "2019-02-28"}
        sig1 = t._sign(params)
        sig2 = NlsToken("ak", "sk")._sign(dict(params))
        self.assertEqual(sig1, sig2)
        self.assertEqual(len(sig1), 28)        # base64(sha1) = 20 字节 -> 28 字符
        self.assertNotEqual(sig1, NlsToken("ak", "other")._sign(dict(params)))

    def test_missing_key_raises(self):
        from lamp_host.voice.nls import NlsToken

        with self.assertRaises(NlsError):
            NlsToken("", "").get()


if __name__ == "__main__":
    unittest.main()
