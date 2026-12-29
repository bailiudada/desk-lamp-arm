"""机械臂运动学的 Python 镜像（与 esp32/lib/core/Kinematics.cpp 逐行对齐）。

这是调试工具的**显示层运动学**，不是第二套权威实现。固件里的 C++ 版本才是真源，
本文件必须由 ``host/tests/test_arm_viewer.py`` 里的黄金用例锁住：
用例直接抄自 ``esp32/test/test_core/test_main.cpp``，一旦哪边改了而另一边没改，测试就红。

坐标系沿用固件约定：
    W 系原点在肩轴下方 L1，x 前 / y 左 / z 上，单位 cm。
    pitch = 肩 + 肘 + 腕，向下为负。
此处保留固件 CD 轴线上的参考点。真实出光口由 lamp_host.world.ArmGeometry 换算。
"""
from __future__ import annotations

import math
from dataclasses import dataclass

L1 = 2.89
L2 = 10.43
L3 = 8.90
L4_DEFAULT = 17.70

LIMITS = {
    "base": (-90.0, 90.0),
    "shoulder": (0.0, 180.0),
    "elbow": (-90.0, 90.0),
    "wrist": (-90.0, 90.0),
}

STATUS_OK = "OK"
STATUS_OUT_OF_REACH = "OUT_OF_REACH"
STATUS_TOO_CLOSE = "TOO_CLOSE"
STATUS_BASE_LIMIT = "BASE_LIMIT"
STATUS_SHOULDER_LIMIT = "SHOULDER_LIMIT"
STATUS_ELBOW_LIMIT = "ELBOW_LIMIT"
STATUS_WRIST_LIMIT = "WRIST_LIMIT"
STATUS_INVALID_INPUT = "INVALID_INPUT"

_link4 = L4_DEFAULT


def set_link4(cm: float) -> None:
    """运行时标定 L4；与固件一样拒绝明显非法的长度。"""
    global _link4
    if 1.0 < cm < 60.0:
        _link4 = float(cm)


def link4() -> float:
    return _link4


@dataclass
class JointAngles:
    base: float = 0.0
    shoulder: float = 90.0
    elbow: float = -45.0
    wrist: float = 0.0

    def as_list(self) -> list[float]:
        return [self.base, self.shoulder, self.elbow, self.wrist]


@dataclass
class WorldPose:
    x: float = 15.0
    y: float = 0.0
    z: float = 15.0
    pitch: float = -30.0


@dataclass
class IkResult:
    status: str = STATUS_INVALID_INPUT
    joints: JointAngles | None = None
    achieved_pitch: float | None = None

    @property
    def ok(self) -> bool:
        return self.status == STATUS_OK


_D2R = math.pi / 180.0
_R2D = 180.0 / math.pi


def forward(j: JointAngles) -> WorldPose:
    """关节角 -> 末端位姿。pitch 是肩+肘+腕的代数和。"""
    b, s, e, w = (getattr(j, k) * _D2R for k in ("base", "shoulder", "elbow", "wrist"))
    a = s + e + w
    r = L2 * math.cos(s) + L3 * math.cos(s + e) + link4() * math.cos(a)
    return WorldPose(
        x=r * math.cos(b),
        y=r * math.sin(b),
        z=L1 + L2 * math.sin(s) + L3 * math.sin(s + e) + link4() * math.sin(a),
        pitch=a * _R2D,
    )


def within_limits(j: JointAngles) -> tuple[bool, str]:
    for name, (lo, hi) in LIMITS.items():
        value = getattr(j, name)
        if value < lo or value > hi:
            return False, {
                "base": STATUS_BASE_LIMIT,
                "shoulder": STATUS_SHOULDER_LIMIT,
                "elbow": STATUS_ELBOW_LIMIT,
                "wrist": STATUS_WRIST_LIMIT,
            }[name]
    return True, STATUS_OK


def inverse(p: WorldPose, *, link_length: float | None = None) -> IkResult:
    """世界位姿 -> 关节角；pitch 是硬约束。与 C++ inverse() 同分支。"""
    if not all(math.isfinite(v) for v in (p.x, p.y, p.z, p.pitch)):
        return IkResult(STATUS_INVALID_INPUT)

    alpha = p.pitch * _D2R
    radius = math.hypot(p.x, p.y)
    base_deg = math.atan2(p.y, p.x) * _R2D
    length = link4() if link_length is None else link_length
    a = radius - length * math.cos(alpha)
    b = p.z - L1 - length * math.sin(alpha)
    cos_elbow = (a * a + b * b - L2 * L2 - L3 * L3) / (2.0 * L2 * L3)

    if cos_elbow > 1.0:
        return IkResult(STATUS_OUT_OF_REACH)
    if cos_elbow < -1.0:
        return IkResult(STATUS_TOO_CLOSE)

    elbow = -math.acos(cos_elbow)
    shoulder = math.atan2(b, a) - math.atan2(L3 * math.sin(elbow), L2 + L3 * math.cos(elbow))
    wrist = alpha - shoulder - elbow
    joints = JointAngles(base_deg, shoulder * _R2D, elbow * _R2D, wrist * _R2D)
    ok, status = within_limits(joints)
    if not ok:
        return IkResult(status, joints=joints)
    return IkResult(STATUS_OK, joints=joints, achieved_pitch=p.pitch)


def inverse_nearest_pitch(p: WorldPose, step_deg: float = 1.0,
                          alpha_min: float = -90.0, alpha_max: float = 0.0) -> IkResult:
    """pitch 不可行时向两侧逐度扫描，返回最近可行姿态（固件 pose 命令的策略）。"""
    exact = inverse(p)
    if exact.ok or exact.status == STATUS_INVALID_INPUT:
        return exact

    if step_deg <= 0:
        step_deg = 1.0
    if alpha_min > alpha_max:
        alpha_min, alpha_max = alpha_max, alpha_min

    d = step_deg
    while d <= (alpha_max - alpha_min) + 1e-3:
        up, down = p.pitch + d, p.pitch - d
        if up <= alpha_max:
            r = inverse(WorldPose(p.x, p.y, p.z, up))
            if r.ok:
                return r
        if down >= alpha_min:
            r = inverse(WorldPose(p.x, p.y, p.z, down))
            if r.ok:
                return r
        if up > alpha_max and down < alpha_min:
            break
        d += step_deg
    return exact


__all__ = [
    "L1", "L2", "L3", "L4_DEFAULT", "LIMITS", "JointAngles", "WorldPose", "IkResult",
    "set_link4", "link4", "forward", "inverse", "inverse_nearest_pitch", "within_limits",
    "STATUS_OK", "STATUS_OUT_OF_REACH", "STATUS_TOO_CLOSE", "STATUS_INVALID_INPUT",
]
