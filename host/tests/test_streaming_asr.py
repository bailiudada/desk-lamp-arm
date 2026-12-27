"""百炼实时 ASR 协议回归。使用本地假音频和模拟 WebSocket。"""
import json
import queue
import sys
import time
import unittest
from types import SimpleNamespace
from unittest.mock import patch, Mock, MagicMock

from lamp_host.voice import paraformer as asr
from lamp_host.voice.hotwords import vocabulary
from lamp_host.runtime import Runtime


class Socket:
    def __init__(self, rejected=False):
        self.inbox = queue.Queue()
        self.rejected = rejected
        self.blocks = 0
        self.closed = False

    def send(self, message):
        command = json.loads(message)
        self.id = command["header"]["task_id"]
        if command["header"]["action"] == "run-task":
            self.payload = command["payload"]
            self.event("task-failed" if self.rejected else "task-started")
        else:
            self.event("result-generated", sentence_id=2, text="鼠标。", sentence_end=True, end_time=1200)
            self.event("task-finished")

    def send_binary(self, data):
        self.blocks += 1
        if self.blocks in (3, 4):
            self.event("result-generated", sentence_id=1, text="照一下", sentence_end=True, end_time=120)

    def event(self, event, **sentence):
        self.inbox.put(json.dumps(dict(header=dict(task_id=self.id, event=event,
                                                    error_code="AccessDenied.Unpurchased"),
                                       payload=dict(output=dict(sentence=sentence)))))

    def recv(self):
        return self.inbox.get(timeout=1)

    def settimeout(self, _):
        pass

    def close(self, timeout):
        self.closed = True


class StreamingTests(unittest.TestCase):
    def run_stream(self, sockets):
        audio = MagicMock(PortAudioError=OSError)
        audio.RawInputStream.return_value.__enter__.return_value.read.side_effect = (
            lambda n: (time.sleep(.002) or bytes(n*2), False))
        ws = SimpleNamespace(WebSocketException=RuntimeError, WebSocketTimeoutException=TimeoutError)
        status = Mock()
        with patch.dict(sys.modules, sounddevice=audio, websocket=ws), patch.object(
                asr, "open_websocket", side_effect=sockets) as connect:
            with asr.recognize(("url", "dummy"), manual_submit=False, on_model=status,
                               hotwords=lambda: {"聚光": 3}, vocabulary_id="legacy") as result:
                self.assertEqual(result[0], "照一下鼠标。")
            for call in connect.call_args_list:
                self.assertEqual(call.args[1:], ("url", "dummy"))
            audio.RawInputStream.assert_called_once()
        self.assertTrue(all(s.closed for s in sockets))
        self.assertGreaterEqual(sockets[-1].blocks * 40, 1500+120)
        return status.call_args.args

    def test_qwen_and_flush(self):
        sock = Socket()
        self.assertEqual(self.run_stream([sock]), (asr.STREAMING, 1, 1500, ""))
        self.assertEqual(sock.payload["model"], asr.STREAMING)
        params = sock.payload["parameters"]
        self.assertEqual(params["max_sentence_silence"], 1500)
        self.assertEqual(params["vocabulary"], {"聚光": 3})
        self.assertNotIn("vocabulary_id", params)

    def test_fallback_only_before_audio(self):
        first, second = Socket(True), Socket()
        status = self.run_stream([first, second])
        self.assertEqual(first.blocks, 0)
        self.assertEqual(status[0], asr.FALLBACK)
        self.assertIn("AccessDenied", status[3])
        self.assertEqual(second.payload["model"], asr.FALLBACK)
        self.assertEqual(second.payload["parameters"]["vocabulary_id"], "legacy")
        self.assertNotIn("vocabulary", second.payload["parameters"])

    def test_dynamic_vocabulary(self):
        rt = Mock()
        with patch("lamp_host.runtime.read_detections", side_effect=[
                [dict(name="杯子",status="stable"),dict(name="耳机",status="missing")], []]), patch(
                "lamp_host.brain.agent.library", side_effect=[
                    {"custom.a": dict(name="开心1",label="开心动作")}, {}]):
            words = Runtime._voice_hotwords(rt)
            self.assertEqual(words["杯子"],4)
            self.assertEqual(words["开心"],3)
            self.assertNotIn("耳机", words)
            self.assertNotIn("开心动作", Runtime._voice_hotwords(rt))
        self.assertNotIn("bad\ntext", vocabulary(["bad\ntext"]))
