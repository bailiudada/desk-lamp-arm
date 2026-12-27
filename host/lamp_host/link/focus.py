"""ID2 聚光位置，主程序和 3D 编辑器共用。"""


def focus_command(target: int, move_ms: int) -> str:
    if type(target) is not int or not 0 <= target <= 800:
        raise ValueError("ID2 目标位置必须是 0–800 的整数")
    if type(move_ms) is not int or not 200 <= move_ms <= 5000:
        raise ValueError("聚光运动时长必须是 200–5000 毫秒的整数")
    return f"servo 2 {target} {move_ms}"
