"""Use the Windows Chinese voice and the selected system playback device."""

import base64
import os
import queue
import subprocess
import threading
import time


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
    def __init__(self):
        self._proc = None
        self._answers = queue.Queue()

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

    def speak(self, text):
        import winsound

        audio = self.synthesize(text)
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
