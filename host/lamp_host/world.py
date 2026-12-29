"""桌面系 D 使用真实出光口，固件系 W 使用 CD 轴线上距腕轴 L4 的参考点。"""
from __future__ import annotations

import math
from dataclasses import dataclass

from tools.arm_viewer.kinematics import L1, link4
from .shade import Riser, ShadeGuard

# 仅兼容旧配置。视觉标定文件的同名字段由 Calib 独立读取。
DEFAULT_DESK_HEIGHT_CM = 12.0
POSE_MAX_Z_CM = 34.2
ILLUMINATION_MAX_Z_CM = 42.0

FRAME_DESK = "desk"          # 对外坐标系
FRAME_FIRMWARE = "firmware"  # 固件内部坐标系


def desk_height_cm(cfg: dict | None = None) -> float:
    """W 原点离桌高度。固件正解已经在 W 中加过一次 L1。"""
    world = (cfg or {}).get("world") or {}
    if "shoulder_height_cm" in world:
        height = float(world["shoulder_height_cm"])
        if not math.isfinite(height) or height <= 0:
            raise ValueError("肩轴高度必须是正的有限值")
        return round(height - L1, 6)
    try:
        h = float(world.get("desk_height_cm", DEFAULT_DESK_HEIGHT_CM))
    except (TypeError, ValueError):
        return DEFAULT_DESK_HEIGHT_CM
    return h if math.isfinite(h) and h > 0 else DEFAULT_DESK_HEIGHT_CM


@dataclass(frozen=True)
class ArmGeometry:
    """从腕轴到光源按实际光轴分解。固件 CD 长度和关节角保持原定义。"""

    h: float
    offset_cm: float = 0.0
    right_cm: float = 0.0  # 从后向前看为正，沿底座局部 -Y，随底座一起转
    shade: ShadeGuard | None = None
    illumination_fallback_z_cm: float | None = None
    outlet_length_cm: float | None = None  # 腕轴至光源在实际光轴上的投影
    outlet_pitch_deg: float = 0.0          # 实际光轴相对固件 CD 的俯仰差
    illumination_wrist_preference_deg: tuple[float, float] | None = None
    illumination_shade_margin_cm: float = 0.
    illumination_joint_margin_deg: float = 0.
    manual_full_height: bool = False

    def __post_init__(self):
        if type(self.manual_full_height) is not bool:
            raise ValueError("manual_full_height 必须是布尔值")
        if not all(map(math.isfinite, (self.h, self.offset_cm, self.right_cm, self.outlet_pitch_deg))):
            raise ValueError("机械臂几何参数必须是有限值")
        if self.outlet_length_cm is not None and not 0 < self.outlet_length_cm < math.inf:
            raise ValueError("腕轴到光源的轴向距离必须是有限正数")
        ceiling = self.illumination_fallback_z_cm
        if ceiling is not None and not POSE_MAX_Z_CM < ceiling <= ILLUMINATION_MAX_Z_CM:
            raise ValueError("照射备用高度应大于 34.2 cm 且不超过 42 cm")
        wrist = self.illumination_wrist_preference_deg
        if wrist is not None and (len(wrist) != 2 or not -90 <= wrist[0] <= wrist[1] <= 90):
            raise ValueError("照射偏好腕角须在 −90° 至 90° 内并按升序排列")
        if (not 0 <= self.illumination_shade_margin_cm < math.inf
                or not 0 <= self.illumination_joint_margin_deg <= 90):
            raise ValueError("照射间隙和关节偏差余量无效")

    @property
    def eccentric(self):
        return bool(self.offset_cm or self.right_cm or self.outlet_pitch_deg
                    or self.outlet_length_cm is not None)

    @property
    def light_length(self):
        return link4() if self.outlet_length_cm is None else self.outlet_length_cm

    def _tip_delta(self, wire_pitch):
        """从固件参考点到实物光源的径向、竖向位移。两点共享腕轴，不重复加 L4。"""
        theta = math.radians(wire_pitch)
        alpha = math.radians(wire_pitch + self.outlet_pitch_deg)
        c, s = math.cos(alpha), math.sin(alpha)
        return (self.light_length*c - link4()*math.cos(theta) - self.offset_cm*s,
                self.light_length*s - link4()*math.sin(theta) + self.offset_cm*c)

    @property
    def shoulder_height_cm(self):
        return round(self.h + L1, 6)

    @classmethod
    def from_config(cls, cfg):
        world = cfg.get("world") or {}
        safety = cfg.get("safety") or {}
        shield = safety.get("shade")
        ceiling = safety.get("illumination_fallback_z_cm")
        wrist = safety.get("illumination_wrist_preference_deg")
        if wrist is not None and not isinstance(wrist, (list, tuple)):
            raise ValueError("照射偏好腕角须为两个角度")
        length = world.get("outlet_length_cm")
        if shield and shield.get("riser") is not None:
            shield = dict(shield, riser=Riser(**shield["riser"]))
        return cls(desk_height_cm(cfg), float(world.get("outlet_offset_cm", 0.0)),
                   float(world.get("outlet_right_cm", 0.0)),
                   ShadeGuard(**shield) if shield is not None else None,
                   float(ceiling) if ceiling is not None else None,
                   float(length) if length is not None else None,
                   float(world.get("outlet_pitch_deg", 0.0)),
                   tuple(map(float, wrist)) if wrist is not None else None,
                   float(safety.get("illumination_shade_margin_cm", 0)),
                   float(safety.get("illumination_joint_margin_deg", 0)),
                   safety.get("manual_full_height", False))

    def axis(self, x, y):
        """由光轴上的点解出沿臂方向的投影和底座朝向的单位向量。"""
        d2 = x*x + y*y
        side = self.right_cm
        if d2 <= side*side:
            raise ValueError("目标太靠近底座轴，无法确定光轴方向")
        r = math.sqrt(d2 - side*side)
        return r, (r*x - side*y)/d2, (r*y + side*x)/d2

    def wire_pose(self, pose):
        """真实出光口 D → 固件参考点 W。与 pose 文本协议一样保留一位小数。"""
        x, y, z, pitch = pose
        pitch = round(pitch - self.outlet_pitch_deg, 1)
        if not all(map(math.isfinite, (x, y, z, pitch))):
            raise ValueError("位姿必须是有限值")
        if self.eccentric:
            dr, dz = self._tip_delta(pitch)
            radius, ux, uy = self.axis(x, y)
            ref = radius - dr
            # 固件由 atan2(y,x) 求底座角。过轴或舍入到零会丢失方位。
            if radius == 0 or ref <= 0:
                raise ValueError("出光口换算后无法确定底座方位")
            x, y = ux * ref, uy * ref
            if round(x, 1) == round(y, 1) == 0:
                raise ValueError("固件参考点舍入后位于底座轴上")
            z -= dz
        return round(x, 1), round(y, 1), round(z - self.h, 1), pitch

    def desk_pose(self, pose, *, base_deg=None):
        """固件参考点 W → 出光口 D。get 有底座角，事件仅有位姿。"""
        x, y, z, pitch = pose
        if self.eccentric:
            dr, dz = self._tip_delta(pitch)
            if base_deg is None:
                if x == y == 0 and (self.right_cm or dr != 0):
                    raise ValueError("底座轴上需要关节角才能确定光轴方向")
                # 底座在 ±90° 内，折回底座后方时投影半径可为负。
                yaw = math.atan2(-y, -x) if x < 0 else math.atan2(y, x)
            else:
                yaw = math.radians(base_deg)
            c, s = math.cos(yaw), math.sin(yaw)
            x += dr * c + self.right_cm * s
            y += dr * s - self.right_cm * c
            z += dz
        return x, y, z + self.h, pitch + self.outlet_pitch_deg

    def event_pose(self, args):
        return [f"{v:.1f}" for v in self.desk_pose(tuple(map(float, args[:4])))]


def to_firmware_z(z_desk: float, h: float) -> float:
    """桌面系 z → 固件系 z。桌面上一点（z=0）在固件系是 −h。"""
    return round(float(z_desk) - float(h), 3)


def to_desk_z(z_fw: float, h: float) -> float:
    """固件系 z → 桌面系 z。``EVT arm.arrived`` 上报的是固件系，进上下文前转。"""
    return round(float(z_fw) + float(h), 3)


__all__ = ["ArmGeometry", "DEFAULT_DESK_HEIGHT_CM", "FRAME_DESK", "FRAME_FIRMWARE",
           "desk_height_cm", "to_firmware_z", "to_desk_z"]
