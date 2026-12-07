"""已烧录 LampSerial 的 24 灯珠 RGB 灯环。"""

import re
import time

from .utterance import control_text


_MODE_ALIASES = {
    "正常白光": "white", "正常的白光": "white", "白色灯光": "white",
    "白光": "white", "白灯": "white", "冷光": "white",
    "暖光": "warm", "暖色": "warm", "黄光": "warm",
    "小夜灯": "night", "夜光": "night", "夜灯": "night", "夜间": "night",
    "呼吸": "breath", "暖光呼吸": "breath",
    "彩色呼吸": "rainbow", "七彩呼吸": "rainbow", "彩虹呼吸": "rainbow",
    "多彩呼吸": "rainbow", "彩虹": "rainbow",
    "蓝色渐变海洋馆级": "ocean", "蓝色渐变的海洋馆": "ocean",
    "蓝色渐变海洋馆": "ocean", "蓝色渐变海洋": "ocean",
    "海洋馆级": "ocean", "海洋馆": "ocean", "蓝色海洋": "ocean",
    "海洋": "ocean", "蓝色渐变": "ocean",
    "红色警示": "warning", "红色警告": "warning", "红灯警示": "warning",
    "警示": "warning", "警告灯": "warning",
    "紫色渐变入睡": "sleep", "紫色渐变助眠": "sleep", "紫色渐变": "sleep",
    "紫色入睡": "sleep", "入睡": "sleep", "睡眠": "sleep", "助眠": "sleep",
}
_MODE_SETTINGS = {
    "white": (55, 0),
    "warm": (50, 100),
    "night": (20, 100),
    "breath": (35, 100),
    "rainbow": (60, 0),
    "ocean": (70, 0),
    "warning": (85, 0),
    "sleep": (35, 0),
}
_BREATH_MODES = {"breath", "rainbow"}
_MODE_WORDS = "|".join(sorted(_MODE_ALIASES, key=len, reverse=True))
_MODE_PHRASE = re.compile(
    r"(?:切(?:换)?(?:到|成|为)?|换(?:成|到|个)?|调(?:成|为|到)|"
    r"(?:打开|开启|开)(?:一个|个)?|来(?:一点|点|一个|个)|用)?"
    rf"({_MODE_WORDS})(?:氛围灯?|灯光|灯)?(?:模式|效果|的感觉)?"
)
_CHINESE_DIGITS = {char: i for i, char in enumerate("零一二三四五六七八九")}
_CHINESE_DIGITS.update({"〇": 0, "两": 2})
_DIGIT = "[零〇一二两三四五六七八九]"
_NUMBER = rf"(?:[0-9]{{1,3}}|一?百|{_DIGIT}?十{_DIGIT}?|{_DIGIT})"
_BRIGHTNESS_PHRASE = re.compile(
    rf"(亮度)?(?:给我)?(调(?:亮|暗)?(?:到|至|成|为)|设(?:到|为|成)|开(?:到|至)|降到|升到|到)?"
    rf"(百分之)?({_NUMBER})([%成])?(?:的)?(亮度)?"
)
_NUMERAL_CHARS = "0-9零〇一二两三四五六七八九十百千"
_AMOUNT = re.compile(rf"百分之{_NUMBER}(?![{_NUMERAL_CHARS}])|(?<![{_NUMERAL_CHARS}]){_NUMBER}[%成]")
_POWER_ON = re.compile(r"打开(?:一下)?(?:台灯|灯光|灯)|开灯|点亮(?:台灯|灯光|灯)")
_POWER_OFF = re.compile(r"(?:关闭|关掉)(?:一下)?(?:台灯|灯光|灯)|关灯|把(?:台灯|灯光|灯)关(?:掉|了)")


def _spoken_brightness(text: str, *, with_mode: bool = False) -> int:
    match = _BRIGHTNESS_PHRASE.fullmatch(text)
    if not match:
        raise ValueError("请说一个 0～100 的亮度百分比")
    label, action, prefix, number, unit, suffix = match.groups()
    if not (with_mode or label or action or suffix or prefix or unit):
        raise ValueError("请说明要调节灯的亮度")
    if number.isascii():
        value = int(number)
    elif number in ("百", "一百"):
        value = 100
    elif "十" in number:
        tens, ones = number.split("十")
        value = 10 * (_CHINESE_DIGITS[tens] if tens else 1) + _CHINESE_DIGITS.get(ones, 0)
    else:
        value = _CHINESE_DIGITS[number]
    if unit == "成" and not prefix:
        value *= 10
    if value > 100 or (prefix and unit == "成"):
        raise ValueError("亮度须在 0% 到 100% 之间")
    return value


def parse_lamp_command(text: str) -> dict[str, int | str]:
    text = control_text(text)
    if re.search(r"机械臂|机械手|抬高|降低一点|向左转|向右转", text):
        raise ValueError("请一次控制一个设备")
    try:
        return _parse_exact(text)
    except ValueError:
        return _parse_lamp_keywords(text)


def _parse_lamp_keywords(text: str) -> dict[str, int | str]:
    matches = [match for match in _MODE_PHRASE.finditer(text)
               if re.search(r"灯|模式|氛围|效果|^(?:切|换|调|开|来|用)", match[0])]
    modes = {_MODE_ALIASES[match[1]] for match in matches}
    off = _POWER_OFF.search(text)
    on = _POWER_ON.search(text)
    if len(modes) > 1 or off and (on or modes):
        raise ValueError("一句话只选择一种灯光")
    if off:
        return {"brightness": 0}
    if re.search(r"[-−负]\s*(?:百分之)?[0-9一二三四五六七八九十百]|\d+\.\d+%|[0-9]{4,}%|百分之[0-9]{4,}", text):
        raise ValueError("亮度须在 0% 到 100% 之间")
    amounts = _AMOUNT.findall(text)
    if not amounts and re.search(r"百分之|%", text):
        raise ValueError("请说一个 0～100 的亮度百分比")
    if not amounts and "亮度" in text:
        plain = re.search(rf"亮度(?:调到|调至|设为|开到)?({_NUMBER})(?![0-9])", text)
        if plain:
            amounts = [plain[1]]
    if len(amounts) > 1:
        raise ValueError("一句话只设一个亮度")
    mode = next(iter(modes), None)
    if mode in _BREATH_MODES and amounts:
        raise ValueError("呼吸灯使用固定亮度变化")
    if amounts and (mode or on or re.search(r"灯|亮度", text)):
        args = {"brightness": _spoken_brightness(amounts[0], with_mode=True)}
        if mode:
            args["mode"] = mode
        return args
    if mode:
        return {"mode": mode}
    if re.search(r"台灯|灯光|灯", text):
        relative = re.findall(r"(?:调亮|调暗|调暖|调冷|亮一点|暗一点|暖一点|冷一点)", text)
        if len(relative) == 1:
            return _parse_exact(relative[0])
    if on:
        return {"brightness": 55}
    raise ValueError("请说一个灯光模式或亮度")


def _parse_exact(text: str) -> dict[str, int | str]:
    text = re.sub(r"^(?:请)?(?:帮我|给我|我想要(?:一个|个)?|我想)?", "", text)
    text = re.sub(r"^(?:把|将)?(?:台灯|灯光|灯)(?:的)?", "", text)
    text = re.sub(r"^(?:把|将)", "", text)
    text = re.sub(r"(?:吧|一下)$", "", text)
    if text in ("钓冷一点", "钓冷点"):
        return {"cct_step": -15}
    if text in ("关灯", "关掉", "关闭"):
        return {"brightness": 0}
    if text in ("开灯", "打开", "点亮"):
        return {"brightness": 55}
    mode_match = _MODE_PHRASE.match(text)
    if mode_match:
        mode = _MODE_ALIASES[mode_match[1]]
        tail = re.sub(r"^(?:然后|再)", "", text[mode_match.end():])
        if mode in _BREATH_MODES and tail:
            raise ValueError("呼吸灯使用固定亮度变化，请只说模式名")
        if tail:
            return {"mode": mode, "brightness": _spoken_brightness(tail, with_mode=True)}
        return {"mode": mode}
    if _BRIGHTNESS_PHRASE.fullmatch(text):
        return {"brightness": _spoken_brightness(text)}
    match = re.fullmatch(r"(?:冷暖|色温)(?:调到|调至|设为|设到)(?:百分之)?([0-9]{1,3})%?", text)
    if match and int(match[1]) <= 100:
        return {"cct": int(match[1])}
    for word, field, delta in (
        ("亮", "brightness_step", 10), ("暗", "brightness_step", -10),
        ("暖", "cct_step", 15), ("冷", "cct_step", -15),
    ):
        if re.fullmatch(rf"(?:再)?(?:调)?{word}(?:一?点)?", text):
            return {field: delta}
    raise ValueError("请说控灯口令，例如「暖光开到60%」「打开小夜灯」「关灯」")


class UsbLamp:
    def __init__(self, name: str):
        self.name = name
        self.port = None

    def close(self):
        if self.port is not None:
            self.port.close()
            self.port = None

    def _request(self, command, expected, deadline):
        if time.monotonic() >= deadline:
            raise TimeoutError("口令已超时")
        self.port.reset_input_buffer()
        self.port.write((command + "\r\n").encode("ascii"))
        self.port.flush()
        reply = re.compile(rf"LAMP {re.escape(expected)} (\d{{1,3}}) (\d{{1,3}})")
        while time.monotonic() < deadline:
            line = self.port.readline().decode("ascii", errors="replace").strip()
            match = reply.fullmatch(line)
            if match and int(match[1]) <= 100 and int(match[2]) <= 100:
                return int(match[1]), int(match[2])
            if line == "LAMP BREATH":
                raise RuntimeError("呼吸灯使用固定亮度变化，请先切换到可调亮度的模式")
            if line == "LAMP ERR":
                if command.startswith("MODE "):
                    raise RuntimeError("灯板拒绝灯光模式，请确认已经烧录最新版灯板固件")
                raise RuntimeError("灯板拒绝了指令")
        raise TimeoutError(f"{self.name} 没有返回 LAMP {expected}")

    def prepare(self):
        if self.port is None:
            # 只在真要开串口时才导入 pyserial，纯逻辑测试不该被它拖住
            import serial

            port = serial.Serial(port=None, baudrate=115200, timeout=0.025, write_timeout=0.25)
            port.port = self.name
            port.dtr = port.rts = False
            port.open()
            self.port = port
        for attempt in range(4):
            try:
                return self._request("GET", "STATE", time.monotonic() + 0.45)
            except TimeoutError:
                if attempt == 3:
                    raise

    def adjust(self, args, deadline):
        if "mode" in args:
            mode = args["mode"]
            default_brightness, warmth = _MODE_SETTINGS[mode]
            brightness = args.get("brightness", default_brightness)
            actual = self._request(f"MODE {mode} {brightness}", f"MODE {mode}",
                                   min(deadline, time.monotonic() + 0.45))
            if actual != (brightness, warmth):
                raise RuntimeError("灯板确认值与请求值不同")
            return actual

        brightness, warmth = self._request("GET", "STATE", min(deadline, time.monotonic() + 0.45))
        brightness = args.get("brightness", brightness + args.get("brightness_step", 0))
        warmth = args.get("cct", warmth + args.get("cct_step", 0))
        target = max(0, min(100, brightness)), max(0, min(100, warmth))
        actual = self._request(f"SET {target[0]} {target[1]}", "OK", min(deadline, time.monotonic() + 0.45))
        if actual != target:
            raise RuntimeError("灯板确认值与请求值不同")
        return actual
