"""语音演示中的情景调光。"""

import re

from ..link.lamp_usb import parse_lamp_command
from ..link.utterance import control_text


FOCUS_REQUEST = re.compile(
    r"(?:我要|我想)?专注(?:学习|阅读|工作|办公|写作|写代码)?(?:灯光?|光|台灯)调(?:[冷亮]一?点?){1,2}"
)


def parse_voice_lamp(utterance: str) -> dict[str, int | str]:
    if re.search(r"[?？]", utterance):
        raise ValueError("疑问句不直接调光")
    text = control_text(utterance)
    if FOCUS_REQUEST.fullmatch(text):
        # 专注预设为主控亮度 90、色温 70，灯板解析器使用反向的暖度。
        return {"brightness": 90, "cct": 30}
    if re.fullmatch(r"(?:太|有点)刺眼了?", text):
        return {"brightness_step": -10}
    return parse_lamp_command(text)
