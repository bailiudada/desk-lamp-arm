"""Controller for the local USB lamp and arm test panel."""

import threading
import time
from collections import deque

from ..link.arm_usb import ARM_MOVES, UsbArm
from ..link.lamp_usb import UsbLamp
from ..runtime import Runtime
from ..voice import paraformer


LAMP_LABELS = {
    "white": "正常白光", "warm": "暖光灯", "night": "夜光灯", "breath": "暖光呼吸",
    "rainbow": "彩色呼吸", "ocean": "海洋氛围", "warning": "红色警示", "sleep": "紫色入睡",
}
ARM_LABELS = dict(zip(ARM_MOVES, (
    "抬高", "降低", "左转", "右转", "左上", "右上", "左下", "右下", "灯头上仰", "灯头下俯",
), strict=True))


class JointPanel:
    def __init__(self, lamp_port="COM7", arm_port="COM8", microphone=None):
        self.lamp = UsbLamp(lamp_port)
        self.arm = UsbArm(arm_port)
        self.runtime = Runtime({}, with_panel=False, connect_device=False)
        self.microphone = microphone
        self.commands = threading.Lock()
        self.state_lock = threading.Lock()
        self.devices = {"lamp": {}, "arm": {}}
        self.history = deque(maxlen=10)
        self.voice = {"phase": "off", "message": "点击开始聆听"}
        self.voice_stop = threading.Event()
        self.voice_worker = None
        self.last_seen = time.monotonic()
        self.exit = threading.Event()
        self.busy = False

    def status(self):
        with self.state_lock:
            self.last_seen = time.monotonic()
            return {
                "devices": {name: state.copy() for name, state in self.devices.items()},
                "voice": self.voice.copy(), "history": list(self.history), "busy": self.busy,
            }

    def scan(self):
        with self.commands:
            state = self.runtime.usb_demo_check(self.lamp, self.arm)
            # Reopen a removed device on the next check or control.
            for name in ("lamp", "arm"):
                if "error" in state[name]:
                    getattr(self, name).close()
            with self.state_lock:
                self.devices = state
            return state

    def _voice_status(self, phase, message):
        with self.state_lock:
            self.voice = {"phase": phase, "message": message}

    def stop_unattended_voice(self):
        if time.monotonic() - self.last_seen > 8 and not self.voice_stop.is_set():
            with self.state_lock:
                if self.voice_worker is not None and self.voice_worker.is_alive():
                    self.voice_stop.set()
                    self.voice = {"phase": "stopping", "message": "面板离线，正在停止聆听"}

    def switch_voice(self, enabled: bool):
        with self.state_lock:
            running = self.voice_worker is not None and self.voice_worker.is_alive()
            if enabled:
                if running and self.voice_stop.is_set():
                    raise RuntimeError("麦克风正在停止，请稍候")
                if not running:
                    self.voice_stop.clear()
                    self.voice = {"phase": "connecting", "message": "正在连接阿里云百炼"}
                    self.voice_worker = threading.Thread(target=self._listen, name="s03-voice", daemon=True)
                    self.voice_worker.start()
            else:
                self.voice_stop.set()
                self.voice = {"phase": "stopping" if running else "off", "message": "正在结束聆听" if running else "已停止聆听"}

    def _listen(self):
        retries = 0
        try:
            config = paraformer.configuration()
            while not self.voice_stop.is_set():
                self._voice_status("connecting", "正在连接阿里云百炼")
                try:
                    with paraformer.recognize(
                        config, self.microphone, manual_submit=False, cancel=self.voice_stop,
                        on_listening=lambda: self._voice_status("listening", "可以说话"),
                    ) as (text, ready_at, speech_end):
                        retries = 0
                        if not self.voice_stop.is_set():
                            self.execute("voice", text, ready_at=ready_at, speech_end=speech_end)
                except paraformer.NoSpeech:
                    retries = 0
                except paraformer.VoiceConnectionTimeout as exc:
                    retries = min(retries + 1, 5)
                    self._voice_status("reconnecting", f"{exc}，正在自动重连")
                    self.voice_stop.wait(min(0.5 * 2 ** (retries - 1), 6))
        except paraformer.VoiceCancelled:
            pass
        except (OSError, RuntimeError, ValueError, ImportError) as exc:
            self._voice_status("error", str(exc))
        finally:
            if self.voice_stop.is_set():
                self._voice_status("off", "已停止聆听")

    def execute(self, source, text, *, device=None, args=None, ready_at=None, speech_end=None):
        if ready_at is None:
            ready_at = time.monotonic()
        if self.exit.is_set():
            return self._record({"result": "failed", "error": "控制面板已退出", "text": text}, source)
        if not self.commands.acquire(blocking=False):
            return self._record({"result": "failed", "error": "设备正在执行上一条指令，请稍候", "text": text}, source)
        with self.state_lock:
            self.busy = True
        try:
            if device == "arm":
                row = {"device": device, **self.runtime.arm_action(self.arm, args, text, ready_at, enable_motion=True)}
            elif device == "lamp":
                if self.lamp.port is None:
                    self.lamp.prepare()
                row = {"device": device, **self.runtime.lamp_action(self.lamp, args, text, ready_at)}
            else:
                row = self.runtime.usb_demo_utterance(
                    self.lamp, self.arm, text, ready_at, speech_end, enable_motion=True,
                )
            with self.state_lock:
                status = self.devices[row["device"]]
                status.pop("error", None)
                status["ready"] = True
                if row["device"] == "lamp":
                    status.update({key: row[key] for key in ("mode", "brightness", "warmth") if key in row})
        except (OSError, RuntimeError, ValueError) as exc:
            row = {"result": "failed", "error": str(exc), "text": text, "device": device}
            # Serial handles may become stale on unplug. Subsequent commands do a fresh preflight.
            if isinstance(exc, OSError) and not isinstance(exc, TimeoutError):
                self.lamp.close()
                self.arm.close()
                with self.state_lock:
                    self.devices = {"lamp": {"error": "串口连接已断开"}, "arm": {"error": "串口连接已断开"}}
        finally:
            with self.state_lock:
                self.busy = False
            self.commands.release()
        return self._record(row, source)

    def _record(self, row, source):
        entry = {"source": source, "time": time.strftime("%H:%M:%S"), **row}
        with self.state_lock:
            self.history.appendleft(entry)
        return entry

    def close(self):
        self.voice_stop.set()
        self.exit.set()
        with self.commands:
            self.lamp.close()
            self.arm.close()
