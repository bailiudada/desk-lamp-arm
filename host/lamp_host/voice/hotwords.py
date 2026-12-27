"""百炼即时热词。每个识别任务重新生成，不上传坐标、ID 或对话历史。"""
import re

BASE = ("停止跟踪", "别跟了", "跟着", "小灯", "开灯", "关灯", "照一下", "照向", "调亮", "调暗", "亮度", "色温",
        "暖光", "冷光", "聚光", "散光", "聚光一点", "散开一点", "呼吸灯", "回到原点",
        "光斑", "往左照", "往右照", "往前照", "往后照", "一点点", "厘米", "微调",
        "点头", "摇头", "撒娇", "坐姿", "驼背", "停止", "屏幕", "鼠标", "键盘")


def vocabulary(names=(), presets=()):
    words = dict.fromkeys(BASE, 2)

    def add(text, weight):
        if not isinstance(text, str):
            return
        text = text.strip()
        if len(words) < 150 and re.fullmatch(r"[一-鿿A-Za-z0-9 ]{1,20}", text):
            words[text] = max(words.get(text, 0), weight)

    for name in names:
        add(name, 4)
    for label in presets:
        add(label, 3)
        if isinstance(label, str):
            stem = label.rstrip("0123456789")
            if len(stem) >= 2:
                add(stem, 3)
    return words
