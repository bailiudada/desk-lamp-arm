"""手机演示专用分镜。位置单位为桌面系厘米，俯仰单位为度。"""
from concurrent.futures import ThreadPoolExecutor
from ..link.focus import FOCUS_MAX, valid_focus_position

WELCOME_LINES = (
    "嗨，我是小灯，一盏会跳舞的台灯！见到你们真开心！",
    "瞧，光能收，也能放！我会照亮书页，还会提醒你坐直哦！",
)
# 每一拍最多跨一档，和原动作的 800 ms 移动同步。
WELCOME_BEATS = (
    ("custom.开心1", (400, 800, 400, 0, 400, 800), (62, 78, 55, 46, 68, 80)),
    ("custom.开心2", (400, 0, 400, 800, 400, 0, 400), (65, 50, 64, 82, 62, 50, 70)),
)


# 标题、卡片副标题、台词。每个动作的光效与落点一起下发。
SHOWS = {
    "welcome": ("开心开场", "开心连跳 · 闪灯", "".join(WELCOME_LINES)),
    "angry": ("生气了", "摇头 · 暖光收紧", "哼！说好只看一眼手机的。再看，我可要生气啦！"),
    "shy": ("害羞了", "躲闪 · 暖光渐柔", "哎呀，别这么夸我嘛。你看，我的灯都快红了。"),
    "curious": ("好奇探头", "侧头 · 聚光探看", "咦？那是什么呀？让我凑近一点，仔细瞧瞧。"),
    "proud": ("满意鼓励", "双点头 · 亮两下", "嗯，嗯！这一题你自己做出来了。送你两颗小星星！"),
    "study": ("学习模式", "照书 · 保持阅读光", "好，咱们开始学习吧。你负责动脑，我负责照亮。"),
    "night": ("晚安谢幕", "挥别 · 收臂熄灯", "今天辛苦啦！明天见。晚安，做个好梦。"),
}
# 坐标、移动时长、停留时长、聚光、亮度、色温。焦距每拍变化最多一档。
CENTER = (24, 0, 28, -14)
DOWN = (25, 0, 23, -24)
BEATS = {
    "angry": [
        (CENTER, 950, 130, 400, 36, 20),
        ((22,-9,27,-14), 650, 80, 400, 67, 8),
        ((22,9,27,-14), 700, 80, 400, 28, 8),
        ((22,-8,27,-14), 800, 80, 800, 68, 8),
        ((22,7,27,-14), 700, 80, 800, 28, 8),
        ((26,0,25,-20), 850, 550, 800, 52, 12),
    ],
    "shy": [
        (CENTER, 950, 80, 400, 48, 32),
        ((22,-9,25,-19), 850, 200, 0, 32, 15),
        ((21,-6,23,-25), 900, 460, 0, 15, 6),
        ((22,6,24,-22), 1050, 250, 0, 22, 10),
        ((24,2,27,-12), 900, 350, 400, 39, 22),
    ],
    "curious": [
        ((21,-6,28,-10), 950, 420, 400, 44, 46),
        ((22,7,27,-18), 850, 380, 0, 32, 42),
        ((25,4,26,-17), 850, 160, 400, 46, 50),
        ((29,1,25,-14), 950, 400, 800, 58, 55),
        ((26,0,27,-12), 900, 220, 400, 47, 46),
    ],
    "proud": [
        (CENTER, 950, 80, 400, 56, 34),
        (DOWN, 800, 90, 0, 36, 28),
        (CENTER, 800, 100, 400, 69, 36),
        (DOWN, 800, 90, 0, 38, 28),
        (CENTER, 800, 130, 400, 62, 36),
    ],
    "study": [
        (CENTER, 1000, 180, 400, 42, 35),
        (DOWN, 950, 150, 0, 56, 46),
    ],
    "night": [
        ((22,-9,28,-10), 1000, 180, 400, 54, 28),
        ((22,9,28,-10), 950, 180, 400, 44, 22),
        ((23,-5,27,-14), 850, 170, 0, 32, 17),
        (DOWN, 1250, 250, 0, 18, 10),
    ],
}


def reading(rt, generation):
    """只选本帧可信目标。已发过照射命令后不因超时再次运动。"""
    book = None
    if rt.refresh_vision():
        book = next((o for o in rt.ctx.state.objects
                     if o.get("name") in ("书", "书本", "book") and o.get("id")
                     and o.get("valid") and not o.get("approx")
                     and o.get("stable", True) and o.get("status") == "stable"
                     and all(o.get(k) is not None for k in "xyz")), None)
    if book:
        ok, detail = rt._dispatch("arm.point_at", dict(target=book["name"],
            object_id=book["id"], _generation=generation, _auto=True))
        if not ok:
            raise RuntimeError(detail)
        return "书本 · " + detail.split("（灯头")[0].split("，灯头")[0]
    rt.link.action("near")
    return "未定位到书本 · 已照近处桌面"


def phases(key):
    """在下发前展开分镜。每段包含播报文本和按顺序执行的预设落点。"""
    if key == "welcome":
        from ..behavior import library
        catalog = library()
        parts = []
        for line, (name, focus, brightness) in zip(WELCOME_LINES, WELCOME_BEATS, strict=True):
            preset = catalog.get(name, {})
            steps = preset.get("steps", ())
            if len(steps) != len(focus):
                raise ValueError(f"{name} 缺失或落点数量已变化，请检查开场编排")
            beats = []
            for i, step in enumerate(steps):
                pose = (preset["_requested"][i] if "_requested" in preset else
                        tuple(step[k] for k in ("x", "y", "z", "pitch")))
                beat = dict(step, focus=focus[i], light=dict(brightness=brightness[i], cct=34))
                beats.append((beat, pose))
            parts.append((name, line, beats))
        return parts

    title, _, line = SHOWS[key]
    beats = [
        (dict(move_ms=ms, hold_ms=hold, focus=focus,
              light=dict(brightness=bri, cct=cct)), pose)
        for pose, ms, hold, focus, bri, cct in BEATS[key]
    ]
    return [(title, line, beats)]


def perform(rt, key, speaker, epoch, active, log):
    from .. import behavior
    link = rt.link
    parts = phases(key)
    result = "灯光和聚光已恢复"
    with link.motion_sequence(epoch, active=active):
        link.wait_idle(interrupt_breathe=True)
        ready, reason = rt._arm_bus_ready()
        if not ready:
            raise RuntimeError(reason or "舵机总线不可用")
        st = link.status()
        behavior.confirmed(link)
        original = link.read_focus()
        if not valid_focus_position(original):
            raise RuntimeError(f"聚光实测 {original} 超出 0–{FOCUS_MAX}，请先检查灯罩行程")
        link._check_sequence()
        if key in ("study", "night"):
            rt.tracking.stop()
        generation = rt.tracking.generation

        def shine(bri, cct):
            link._check_sequence()
            link.light(bri, cct)
            behavior.confirmed(link)

        complete = False
        try:
            if key == "welcome":
                log("开场 1/3 · 暖光眨眼")
                for level in (64, 22, 72, 25, 68):
                    shine(level, 34)
                    behavior.delay(link, .30)
            with ThreadPoolExecutor(max_workers=1) as pool:
                for phase, (title, line, beats) in enumerate(parts):
                    link._check_sequence()
                    if key == "welcome":
                        log(("开场 2/3 · 开心问好", "开场 3/3 · 介绍本领")[phase])
                    speech = pool.submit(speaker.speak, line)
                    for i, (step, pose) in enumerate(beats, 1):
                        link._check_sequence()
                        if speech.done():
                            speech.result()
                        if key != "welcome":
                            log(f"{title} · {i}/{len(beats)}")
                        behavior._step(rt, title, i, len(beats), step, pose)
                    if phase + 1 < len(parts):
                        speech.result()
                if key == "proud":
                    for level in (32, 78, 32, 78):
                        shine(level, 32)
                        behavior.delay(link, .32)
                elif key == "study":
                    link._check_sequence()
                    result = reading(rt, generation)
                    behavior.confirmed(link)
                    link.wait_idle()
                    shine(75, 48)
                elif key == "night":
                    for level in (12, 7, 3):
                        shine(level, 8)
                        behavior.delay(link, .35)
                    speech.result()
                    link._check_sequence()
                    link.action("sleep")
                    behavior.confirmed(link)
                    link.wait_idle()
                    shine(0, 8)
                    result = "已收臂熄灯"
                speech.result()
                link._check_sequence()
                complete = True
        finally:
            if active() and link.motion_epoch == epoch and (
                    not complete or key not in ("study", "night")):
                shine(st.light_bri, st.light_cct)
                if complete:
                    delta = abs(original - link.read_focus())
                    if key != "welcome" or delta > 8:
                        ms = max(900 if key == "welcome" else 500, delta * 2)
                        link.preset_focus(original, ms)
                        behavior.confirmed(link)
                        behavior.delay(link, ms / 1000 + .15)
                        actual = link.read_focus()
                        if not valid_focus_position(actual) or abs(actual - original) > 8:
                            raise RuntimeError("聚光未恢复到原位置")
        return result
