"""预设播放与主动提醒。与语音、面板共享执行链路和急停代号。"""

import threading
import time
from .aim import plan_pose
from .brain.agent import library
from .brain.brain import Plan, ToolCall
from .link.focus import FOCUS_COMMANDS, FOCUS_LEVELS, FOCUS_MAX, valid_focus_position
from .link.light import check_preset_brightness
from .panel.state import parse_pose_text


def delay(link, seconds):
    end = time.monotonic() + seconds
    while True:
        link._check_sequence()
        left = end - time.monotonic()
        if left <= 0:
            return
        time.sleep(min(left, 0.08))


def confirmed(link):
    if not link.last_ok:
        raise RuntimeError(link.last_error or "设备未确认")


def set_focus(link, value):
    """ID2 独立运动不体现在 arm.busy 中，等待后用实测位置确认。"""
    tolerance = 8
    if not ((type(value) is int and value in FOCUS_COMMANDS) or value in ("up", "down")):
        raise ValueError(f"聚光仅支持 0、400、{FOCUS_MAX}、旧档 800 或上下调一档")
    current = link.read_focus()
    if value in ("up", "down") and not valid_focus_position(current):
        return False, f"聚光实测 {current} 超出 0–{FOCUS_MAX}，请先检查灯罩行程"
    if value == "up":
        target = next((v for v in FOCUS_LEVELS if v > current + tolerance), FOCUS_MAX)
    elif value == "down":
        target = next((v for v in reversed(FOCUS_LEVELS) if v < current - tolerance), 0)
    else:
        target = value
    if valid_focus_position(current) and abs(current - target) <= tolerance:
        return True, f"聚光已在 {target} 档，实测 {current}"
    ms = max(500, 2 * abs(current - target))
    link.preset_focus(target, ms)
    confirmed(link)
    delay(link, ms / 1000 + 0.15)
    actual = link.read_focus()
    if not valid_focus_position(actual) or abs(actual - target) > tolerance:
        return False, f"聚光未到位，目标 {target}，实测 {actual}"
    return True, f"聚光已调至 {target} 档，实测 {actual}"


def snapshot(link):
    joints = parse_pose_text(link._cmd("get")).get("joints")
    confirmed(link)
    if not joints:
        raise ValueError("无法保存原姿态")
    st = link.status()
    confirmed(link)
    return joints, (st.light_bri, st.light_cct)


def restore(link, saved, pose=True, light=True):
    joints, levels = saved
    link._check_sequence()
    if pose:
        link.joint(*(joints[k] for k in ("base", "shoulder", "elbow", "wrist")))
        confirmed(link)
        link.wait_idle()
    if light:
        link.light(*levels)
        confirmed(link)


def _step(rt, key, index, total, step, requested):
    link = rt.link
    prefix = f"{key} 落点 {index}/{total}"
    start = time.monotonic()

    def log(message, level="info"):
        text = f"{prefix} {message}"
        if rt.panel:
            rt.panel.hub.log("PRESET", text, level=level)
        else:
            print(text, flush=True)

    def report(command, lines):
        body = " | ".join(str(line) for line in (lines or []))[:450]
        log(f"{command} 回包 {body} {link.last_ack or link.last_error}",
            "info" if link.last_ok else "warn")

    phase = "规划"
    try:
        log(f"原始目标 {requested} (cm,°) 运动 {step['move_ms']}ms 停留 {step['hold_ms']}ms "
            f"聚光 {step.get('focus', '保持')} 灯光 {step.get('light', '保持')}")
        rejected = []
        while True:
            link._check_sequence()
            aim = plan_pose(*requested, geometry=rt.geometry, bounds=rt.pose_bounds,
                            illuminate=False, excluded=rejected)
            x, y, z, pitch = aim.pose
            adjusted = aim.pose != requested
            log(f"{'自动调整' if adjusted else '原位'} 桌面 {aim.pose} 位置偏差 {aim.miss:.2f}cm "
                f"俯仰变化 {pitch-requested[3]:+.1f}° 固件 Z={rt.geometry.wire_pose(aim.pose)[2]:.1f}cm")
            phase = "pose"
            if rt.geometry.shade:
                link.check_pose_path(rt.geometry.wire_pose(aim.pose))
            lines = link.pose(x, y, z, pitch, step["move_ms"])
            report(phase, lines)
            if link.last_ok:
                break
            # 仅明确的几何拒绝可以改目标重发。超时或断线时不确定是否已运动。
            if (link.last_ack != "ERR pose" or len(rejected) >= 2
                    or link.last_error not in ("OUT_OF_REACH", "LIMIT_VIOLATION", "TOO_CLOSE")):
                confirmed(link)
            rejected.append(aim.pose)
            phase = "重新规划"
        if "focus" in step:
            phase = "聚光"
            report(phase, link.preset_focus(step["focus"], step["move_ms"]))
            confirmed(link)
        if step.get("light"):
            phase = "灯光"
            report(phase, link.light(**step["light"]))
            confirmed(link)
        phase = "等待到位"
        link.wait_idle()
        delay(link, step["hold_ms"] / 1000)
        log(f"主控已空闲，落点完成，耗时 {(time.monotonic()-start)*1000:.0f}ms", "success")
        return adjusted
    except Exception as exc:
        log(f"{phase}失败 {exc}，耗时 {(time.monotonic()-start)*1000:.0f}ms", "error")
        raise RuntimeError(f"{prefix} {phase}失败 {exc}") from exc


def play(rt, key):
    preset = library().get(key)
    if not preset or preset != rt.selected_presets.get(key):
        raise ValueError("预设已变化，请重新选择")
    ready, detail = rt._arm_bus_ready()
    if not ready:
        raise RuntimeError(detail or "舵机总线不可用")
    meta = preset.get("metadata", {})
    link = rt.link
    check_preset_brightness(link, preset["steps"])
    saved = (
        snapshot(link)
        if meta.get("restore_pose") or meta.get("restore_light")
        else None
    )
    adjusted = 0
    steps = preset["steps"]
    for i, step in enumerate(steps):
        requested = (preset["_requested"][i] if "_requested" in preset else
                     tuple(step[k] for k in ("x", "y", "z", "pitch")))
        adjusted += _step(rt, key, i+1, len(steps), step, requested)
    if saved:
        restore(link, saved, meta.get("restore_pose"), meta.get("restore_light"))
    return True, f"预设已完成，共 {len(steps)} 个落点，自动调整 {adjusted} 个"


def run_preset(rt, key):
    epoch = getattr(rt.link, "motion_epoch", None)
    with rt._utter_lock:
        rt.selected_presets = library()
        if key == "builtin.sajiao":
            plan = Plan(
                [ToolCall("arm.action", {"name": part}) for part in ("shake", "nod")]
            )
        else:
            plan = Plan([ToolCall("arm.preset", {"id": key})])
        rt.execute(plan, epoch=epoch)
        rec = plan._records[-1]
        return {"ok": rec.ok, "detail": rec.detail}


def schedule(rt):
    if rt.notice_busy or rt._utter_lock.locked() or rt._stop.is_set():
        return
    voice = rt.voice
    if not hasattr(rt.brain, "decide") or not rt.panel or not voice or rt._capture.locked():
        return
    if (not voice.speak_reply or voice._cancel is not None
            or voice.phase in ("thinking", "speaking", "connecting")):
        return
    st = rt.panel.cache.snapshot().get("status") or {}
    if st.get("busy") or st.get("arm") == "MOVING":
        return
    events = rt.senses.due(reserve=True)
    if not events:
        return
    rt.notice_busy = True

    def worker():
        captured = rt._capture.acquire(False)
        resume = False
        try:
            if not captured or rt._stop.is_set():
                return
            resume = bool(voice._thread and voice._thread.is_alive())
            if resume:
                voice.stop()
                if voice._thread.is_alive():
                    return
            rt.on_utterance("、".join(events), source="reminder")
        except Exception as exc:
            print("[提醒]", type(exc).__name__)
        finally:
            try:
                if captured:
                    try:
                        if resume and not rt._stop.is_set() and not voice._thread.is_alive():
                            voice.start()
                    finally:
                        rt._capture.release()
            finally:
                rt.notice_busy = False

    threading.Thread(target=worker, daemon=True, name="reminder").start()
