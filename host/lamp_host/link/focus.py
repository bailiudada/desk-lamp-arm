"""ID2 聚光位置，主程序和 3D 编辑器共用。"""

FOCUS_MAX = 900
FOCUS_LEVELS = (0, 400, FOCUS_MAX)
# 旧版手机或语音明确指定 800 时按原值执行，不把旧档位映射到新端点。
FOCUS_COMMANDS = (*FOCUS_LEVELS, 800)


def valid_focus_position(value: object) -> bool:
    """可下发的位置。舵机回读仍保留完整的 0–1000，不能截断成目标。"""
    return type(value) is int and 0 <= value <= FOCUS_MAX


def focus_command(target: int, move_ms: int) -> str:
    if not valid_focus_position(target):
        raise ValueError(f"ID2 目标位置必须是 0–{FOCUS_MAX} 的整数")
    if type(move_ms) is not int or not 200 <= move_ms <= 5000:
        raise ValueError("聚光运动时长必须是 200–5000 毫秒的整数")
    return f"servo 2 {target} {move_ms}"
