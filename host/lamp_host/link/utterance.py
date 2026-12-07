import re
import unicodedata


def control_text(text: str) -> str:
    text = re.sub(r"[\s，。！!？?、,]", "", unicodedata.normalize("NFKC", text))
    if re.search(r"不要|不想|暂不|(?<![特区分识])别(?![的人处])|不用|无需|不许|不必|停止|取消|如果|假设|比如|例如|"
                 r"是什么意思|会不会|能否识别|什么是|怎么操作|我觉得|我看到|我看见", text):
        raise ValueError("请直接说一条要执行的控制口令")
    return text
