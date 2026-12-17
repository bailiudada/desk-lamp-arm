"""Play a natural Mandarin voice with a local Windows fallback."""

import base64
import io
import json
import os
import queue
import subprocess
import threading
import time
import uuid
import wave

from .paraformer import configuration, frame, open_websocket

# 云端 CosyVoice 单次合成（含握手）实测约 0.8s；1.35s 太紧，网络稍抖就每轮
# 都退回 Windows 本地音色，听感像"换人了"。3s 仍远小于正常对话等待上限。
_CLOUD_WAIT = 3.0
_SAMPLE_RATE = 24000


def _cosyvoice_wav(text, timeout):
    import websocket

    deadline = time.monotonic() + timeout
    task = uuid.uuid4().hex
    pcm = bytearray()
    try:
        ws = open_websocket(websocket, *configuration(), timeout=timeout)
        try:
            parameters = dict(text_type="PlainText", voice="longwan_v3", format="pcm",
                              sample_rate=_SAMPLE_RATE, volume=48, rate=0.96, pitch=1)
            ws.send(frame("run-task", task, dict(task_group="audio", task="tts",
                          function="SpeechSynthesizer", model="cosyvoice-v3-flash",
                          parameters=parameters, input={})))
            while (remaining := deadline - time.monotonic()) > 0:
                ws.settimeout(remaining)
                message = ws.recv()
                if not message:
                    return None
                if isinstance(message, bytes):
                    pcm.extend(message)
                    continue
                event = json.loads(message).get("header", {}).get("event")
                if event == "task-started":
                    ws.send(frame("continue-task", task, {"input": {"text": text}}))
                    ws.send(frame("finish-task", task, {"input": {}}))
                elif event == "task-failed":
                    return None
                elif event == "task-finished":
                    break
            else:
                return None
        finally:
            ws.shutdown()
    except websocket.WebSocketException:
        return None
    if not pcm or len(pcm) % 2:
        return None
    data = io.BytesIO()
    with wave.open(data, "wb") as audio:
        audio.setnchannels(1)
        audio.setsampwidth(2)
        audio.setframerate(_SAMPLE_RATE)
        audio.writeframes(pcm)
    return data.getvalue()


_SYNTHESIZE = r"""
$ErrorActionPreference = 'Stop'
Add-Type -AssemblyName System.Speech
$voice = New-Object System.Speech.Synthesis.SpeechSynthesizer
$chinese = $voice.GetInstalledVoices() | Where-Object { $_.Enabled -and $_.VoiceInfo.Culture.Name -eq 'zh-CN' } | Select-Object -First 1
if (!$chinese) { [Console]::WriteLine('ERROR no zh-CN voice'); exit 1 }
$voice.SelectVoice($chinese.VoiceInfo.Name)
$voice.Rate = 1
[Console]::WriteLine('READY')
while ($null -ne ($line = [Console]::ReadLine())) {
    $wave = New-Object System.IO.MemoryStream
    try {
        $voice.SetOutputToWaveStream($wave)
        $voice.Speak([Text.Encoding]::UTF8.GetString([Convert]::FromBase64String($line)))
        $voice.SetOutputToNull()
        [Console]::WriteLine([Convert]::ToBase64String($wave.ToArray()))
    } catch {
        $voice.SetOutputToNull()
        [Console]::WriteLine('ERROR synthesis failed')
    } finally { $wave.Dispose() }
}
"""


class WindowsSpeaker:
    def __init__(self, *, natural=False):
        self._proc = None
        self._answers = queue.Queue()
        self._natural = natural
        self._cloud_busy = threading.Lock()
        self.last_source = "windows"

    def __enter__(self):
        if os.name != "nt":
            raise RuntimeError("现场播报入口需要 Windows 中文语音")
        powershell = os.path.join(os.environ.get("SystemRoot", r"C:\Windows"),
                                  "System32", "WindowsPowerShell", "v1.0", "powershell.exe")
        self._proc = subprocess.Popen(
            [powershell, "-NoProfile", "-NonInteractive", "-Command", _SYNTHESIZE],
            stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL,
            creationflags=subprocess.CREATE_NO_WINDOW,
        )
        threading.Thread(target=self._read, daemon=True).start()
        try:
            if self._answer(8) != b"READY":
                raise RuntimeError("未找到 Windows 普通话语音，请在 Windows 语音设置添加中文语音")
        except Exception:
            self.__exit__(None, None, None)
            raise
        return self

    def _read(self):
        for line in self._proc.stdout:
            self._answers.put(line.strip())
        self._answers.put(b"")

    def _answer(self, timeout):
        try:
            return self._answers.get(timeout=timeout)
        except queue.Empty as exc:
            self._proc.kill()
            raise RuntimeError("Windows 中文语音合成超时") from exc

    def synthesize(self, text):
        try:
            self._proc.stdin.write(base64.b64encode(text.encode("utf-8")) + b"\n")
            self._proc.stdin.flush()
        except OSError as exc:
            raise RuntimeError("Windows 中文语音进程已退出") from exc
        reply = self._answer(2)
        if not reply or reply.startswith(b"ERROR"):
            raise RuntimeError("Windows 中文语音合成失败")
        return base64.b64decode(reply, validate=True)

    def _prepare_audio(self, text, cloud_deadline):
        self.last_source = "windows"
        timeout = _CLOUD_WAIT
        if cloud_deadline is not None:
            timeout = min(timeout, cloud_deadline - time.monotonic())
        if not self._natural or timeout <= 0.1 or not self._cloud_busy.acquire(blocking=False):
            return self.synthesize(text)

        result = queue.Queue(maxsize=1)

        def generate():
            try:
                result.put(_cosyvoice_wav(text, timeout))
            except (ImportError, OSError, RuntimeError, ValueError):
                result.put(None)
            finally:
                self._cloud_busy.release()

        threading.Thread(target=generate, daemon=True).start()
        try:
            audio = result.get(timeout=timeout)
        except queue.Empty:
            audio = None
        if audio:
            self.last_source = "cosyvoice"
            return audio
        return self.synthesize(text)

    def speak(self, text, *, cloud_deadline=None):
        import winsound

        audio = self._prepare_audio(text, cloud_deadline)
        started = time.monotonic()
        winsound.PlaySound(audio, winsound.SND_MEMORY)
        return started

    def __exit__(self, *_):
        if self._proc is not None:
            self._proc.stdin.close()
            try:
                self._proc.wait(timeout=2)
            except subprocess.TimeoutExpired:
                self._proc.kill()
                self._proc.wait()
            self._proc.stdout.close()
