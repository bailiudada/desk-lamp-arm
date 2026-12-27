import json
import os
import queue
import re
import ssl
import threading
import time
import uuid
from array import array
from contextlib import contextmanager
from pathlib import Path
from urllib.parse import urlsplit

from ..cloud import connect_ipv4, dashscope_host


def local_key():
    if os.name != "nt":
        return ""
    unreadable = False
    for path in dict.fromkeys(_profile_key_paths()):
        try:
            encrypted = path.read_bytes()
        except FileNotFoundError:
            continue
        except OSError:
            unreadable = True
            continue
        try:
            key = _unprotect_key(encrypted)
            if key:
                return key
        except (OSError, UnicodeError):
            unreadable = True
    if unreadable:
        raise RuntimeError("已找到加密的百炼密钥，但当前 Windows 用户无法解密。请用原来保存密钥的 Windows 账户启动。")
    return ""


def _profile_key_paths():
    import ctypes
    from ctypes import wintypes

    local_folder = ctypes.create_unicode_buffer(wintypes.MAX_PATH)
    ctypes.windll.shell32.SHGetFolderPathW(None, 0x001C, None, 0, local_folder)
    profile = os.environ.get("USERPROFILE")
    folders = (local_folder.value, os.environ.get("LOCALAPPDATA"),
               Path(profile) / "AppData" / "Local" if profile else None)
    return (Path(folder) / "S03_VoiceControl" / "dashscope.key" for folder in folders if folder)


def _unprotect_key(encrypted: bytes) -> str:
    import ctypes
    from ctypes import wintypes

    class DataBlob(ctypes.Structure):
        _fields_ = [("size", wintypes.DWORD), ("data", ctypes.c_void_p)]

    buffer = ctypes.create_string_buffer(encrypted)
    source = DataBlob(len(encrypted), ctypes.addressof(buffer))
    result = DataBlob()
    unprotect = ctypes.WinDLL("crypt32", use_last_error=True).CryptUnprotectData
    unprotect.argtypes = (ctypes.POINTER(DataBlob), ctypes.c_void_p, ctypes.c_void_p,
                          ctypes.c_void_p, ctypes.c_void_p, wintypes.DWORD, ctypes.POINTER(DataBlob))
    unprotect.restype = wintypes.BOOL
    if not unprotect(ctypes.byref(source), None, None, None, None, 1, ctypes.byref(result)):
        raise ctypes.WinError(ctypes.get_last_error())
    free = ctypes.windll.kernel32.LocalFree
    free.argtypes = (ctypes.c_void_p,)
    free.restype = ctypes.c_void_p
    try:
        return ctypes.string_at(result.data, result.size).decode("utf-8").strip()
    finally:
        ctypes.memset(result.data, 0, result.size)
        free(result.data)


def configuration():
    key = os.environ.get("DASHSCOPE_API_KEY", "").strip() or local_key()
    if not key:
        raise RuntimeError("未找到百炼密钥。请设置 DASHSCOPE_API_KEY 或配置本机加密密钥后重试。")
    workspace = os.environ.get("DASHSCOPE_WORKSPACE_ID", "").strip()
    host = dashscope_host(workspace)
    return f"wss://{host}/api-ws/v1/inference", key


def frame(action, task_id, payload):
    return json.dumps({"header": {"action": action, "task_id": task_id,
                                  "streaming": "duplex"},
                       "payload": payload})


def open_websocket(websocket, url, key, *, timeout=5):
    endpoint = urlsplit(url)
    host = endpoint.hostname or ""
    if not (host == dashscope_host() or re.fullmatch(r"[a-z0-9-]+\.cn-beijing\.maas\.aliyuncs\.com", host)):
        raise ValueError("语音识别仅允许阿里云百炼地址")
    if url != f"wss://{host}/api-ws/v1/inference":
        raise ValueError("百炼语音 WebSocket 地址格式无效")
    tcp = connect_ipv4((host, 443), timeout=timeout)
    try:
        tls = ssl.create_default_context().wrap_socket(tcp, server_hostname=host)
    except OSError:
        tcp.close()
        raise
    try:
        return websocket.create_connection(url, socket=tls, timeout=timeout, redirect_limit=0,
                                           header={"Authorization": f"Bearer {key}"})
    except (OSError, websocket.WebSocketException):
        tls.close()
        raise


def final_sentence(event):
    sentence = event.get("payload", {}).get("output", {}).get("sentence") or {}
    if sentence.get("sentence_end") is not True or sentence.get("heartbeat"):
        return None
    text = (sentence.get("text") or "").strip()
    if not text:
        return None
    end = sentence.get("end_time")
    if not isinstance(end, int):
        end = max((word["end_time"] for word in sentence.get("words") or []
                   if isinstance(word.get("end_time"), int)), default=None)
    return text, end


def enter_pressed():
    if os.name != "nt":
        return False
    import msvcrt

    return msvcrt.kbhit() and msvcrt.getwch() in ("\r", "\n")


class NoSpeech(TimeoutError):
    """已建立语音连接，但这一轮没有完整口令。"""


class VoiceConnectionTimeout(RuntimeError):
    """百炼连接或 WebSocket 等待超时。"""


class VoiceCancelled(RuntimeError):
    """已由本地控制面板停止。"""


STREAMING = "qwen-audio-3.1-asr-flash-streaming"
FALLBACK = "paraformer-realtime-v2"


def parameters(model, rate, silence, words, vocabulary_id):
    args = dict(format="pcm", sample_rate=rate, language_hints=["zh"],
                max_sentence_silence=silence)
    if model == STREAMING:
        args["vocabulary"] = words
        args["multi_threshold_mode_enabled"] = False
    else:
        args["disfluency_removal_enabled"] = True
        if vocabulary_id:
            args["vocabulary_id"] = str(vocabulary_id)
    return args


def start_task(ws, config, model, args):
    url, key = config
    sock = open_websocket(ws, url, key)
    try:
        task_id = uuid.uuid4().hex
        sock.send(frame("run-task", task_id, {
            "task_group": "audio", "task": "asr", "function": "recognition",
            "model": model, "parameters": args, "input": {},
        }))
        header = json.loads(sock.recv())["header"]
        if header.get("task_id") != task_id or header.get("event") != "task-started":
            raise task_failure(header, model)
        return sock, task_id
    except Exception:
        sock.close(timeout=0)
        raise


def task_failure(header, model=STREAMING):
    code = header.get("error_code", "unexpected_event")
    if code == "NO_VALID_AUDIO_ERROR":
        return NoSpeech("没有收到有效语音")
    if code == "AccessDenied.Unpurchased":
        return RuntimeError(f"百炼未开通 {model}（AccessDenied.Unpurchased）")
    if re.search(r"TIMEOUT|THROTTL|SERVICE_UNAVAILABLE|INTERNAL_ERROR|SERVER_ERROR|SYSTEM_BUSY", str(code), re.I):
        return VoiceConnectionTimeout(f"百炼语音任务暂不可用（{code}）")
    return RuntimeError(f"云语音任务失败（{code}）")


@contextmanager
def recognize(config, microphone=None, *, manual_submit=True, cancel=None, on_listening=None,
              vocabulary_id: str | None = None, max_sentence_silence: int = 1500,
              model=STREAMING, hotwords=None, on_model=None):
    import sounddevice as audio
    import websocket

    from .hotwords import vocabulary
    if model not in (STREAMING, FALLBACK):
        raise ValueError("未知的语音识别模型")
    rate = 16000
    try:
        audio.check_input_settings(device=microphone, channels=1, dtype="int16", samplerate=rate)
    except audio.PortAudioError:
        try:
            rate = int(audio.query_devices(microphone, "input")["default_samplerate"])
        except (ValueError, audio.PortAudioError):
            raise RuntimeError("无法打开麦克风，请检查 Windows 的输入设备") from None
    results = queue.Queue()
    task_done = threading.Event()
    socket = None
    receiver = None
    partials = 0

    def ensure_active():
        if cancel is not None and cancel.is_set():
            raise VoiceCancelled()

    def receive():
        nonlocal partials
        try:
            while not task_done.is_set():
                event = json.loads(socket.recv())
                arrived_at = time.monotonic()
                header = event["header"]
                if header.get("task_id") != task_id:
                    continue
                if header["event"] == "task-failed":
                    raise task_failure(header, selected)
                if header["event"] == "task-finished":
                    break
                if header["event"] == "result-generated":
                    sentence = event.get("payload", {}).get("output", {}).get("sentence") or {}
                    if sentence.get("text") and not sentence.get("heartbeat"):
                        final = final_sentence(event)
                        if not final:
                            partials += 1
                        results.put((sentence.get("sentence_id"), final, arrived_at))
        except (RuntimeError, ValueError, KeyError, TypeError, OSError, websocket.WebSocketException) as exc:
            results.put(exc)
        finally:
            task_done.set()

    try:
        ensure_active()
        silence = max(200, min(6000, int(max_sentence_silence)))
        try:
            words = hotwords() if hotwords else vocabulary()
        except (OSError, ValueError, TypeError, KeyError):
            words = vocabulary()
        reason = ""
        # 只在麦克风采集前切换服务，避免同一句话触发两次动作。
        for selected in dict.fromkeys((model, FALLBACK)):
            ensure_active()
            args = parameters(selected, rate, silence, words, vocabulary_id)
            try:
                socket, task_id = start_task(websocket, config, selected, args)
                break
            except (RuntimeError, OSError, websocket.WebSocketException) as exc:
                if selected == FALLBACK or isinstance(exc, NoSpeech):
                    raise
                reason = str(exc) if isinstance(exc, RuntimeError) else type(exc).__name__
        if on_model:
            on_model(selected, len(args.get("vocabulary", {})), silence, reason)
        elif reason:
            print(f"[ASR] {reason}，已回退到 {selected}", flush=True)
        # 给录音和后续收尾留余量，避免空闲时接收线程先超时。
        socket.settimeout(16)
        receiver = threading.Thread(target=receive, daemon=True)
        receiver.start()
        block = rate // 25
        segments = {}
        pending = False
        end_ms = None
        arrived_at = None
        sent_ms = 0
        peak = 0

        def collect():
            nonlocal pending, end_ms, arrived_at
            while True:
                try:
                    result = results.get_nowait()
                except queue.Empty:
                    return
                if isinstance(result, Exception):
                    raise result
                sid, final, arrived = result
                pending = final is None
                if final:
                    text, end_ms = final
                    segments[sid if sid is not None else ("end", end_ms, text)] = text
                    arrived_at = arrived

        with audio.RawInputStream(device=microphone, samplerate=rate, channels=1,
                                  dtype="int16", blocksize=block, latency="low") as stream:
            ensure_active()
            started_at = time.monotonic()
            prompt = "请说一句中文口令"
            if manual_submit:
                prompt += "，说完可按回车提交"
            if on_listening is None:
                print(prompt, flush=True)
            else:
                on_listening()
            while time.monotonic() - started_at < 12 and not (manual_submit and enter_pressed()):
                ensure_active()
                pcm, overflowed = stream.read(block)
                if overflowed:
                    raise RuntimeError("麦克风采集溢出，请重说")
                packet = bytes(pcm)
                samples = array("h", packet)
                peak = max(peak, max(samples, default=0), -min(samples, default=0))
                collect()
                if task_done.is_set():
                    break
                socket.send_binary(packet)
                sent_ms += len(samples) * 1000 / rate
                # 云端可能提前分句，按音频时间补足剩余静音，不再额外等待整个阈值。
                if segments and not pending and (end_ms is None or sent_ms >= end_ms + silence):
                    break
        ensure_active()
        if not task_done.is_set():
            socket.send(frame("finish-task", task_id, {"input": {}}))
        until = time.monotonic() + 3
        while not task_done.wait(.05):
            ensure_active()
            if time.monotonic() >= until:
                raise VoiceConnectionTimeout("语音任务收尾超时，未提交不完整口令")
        collect()
        ensure_active()
        if not segments or pending:
            raise NoSpeech(f"未收到完整语音口令（麦克风峰值 {peak}/32768，云端中间结果 {partials} 条）")
        text = "".join(segments.values())
        speech_end = started_at + end_ms / 1000 if end_ms is not None else None
        if speech_end is not None and speech_end > arrived_at:
            speech_end = None
        yield text, arrived_at, speech_end
    except websocket.WebSocketTimeoutException:
        raise VoiceConnectionTimeout("等待百炼语音响应超时") from None
    except NoSpeech:
        raise
    except (OSError, websocket.WebSocketException):
        raise VoiceConnectionTimeout("百炼语音连接中断") from None
    except audio.PortAudioError:
        raise RuntimeError("麦克风打开失败，请检查 Windows 的输入设备") from None
    finally:
        task_done.set()
        if socket is not None:
            socket.close(timeout=0)
        if receiver is not None:
            receiver.join(timeout=0.1)
