"""灯板使用 8 位亮度原值。色温始终按 0 暖、100 冷发送。"""

BRIGHTNESS_MAX = 200
LEGACY_MAX = 100


def valid_light(brightness: object, cct: object) -> bool:
    return (type(brightness) is int and 0 <= brightness <= BRIGHTNESS_MAX
            and type(cct) is int and 0 <= cct <= 100)


def check_preset_brightness(link, steps):
    """在任一落点开始运动前确认整套预设可用。"""
    peak = max((s.get("light", {}).get("brightness", 0) for s in steps), default=0)
    if peak > LEGACY_MAX:
        link.require_brightness(peak)
