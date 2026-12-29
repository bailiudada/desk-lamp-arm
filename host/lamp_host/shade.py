"""灯罩包络与关节插值路径检查，长度单位 cm，俯仰角向下为负。"""
from __future__ import annotations

import math
from dataclasses import dataclass, replace
from functools import lru_cache
from itertools import product
from typing import TYPE_CHECKING

from tools.arm_viewer.kinematics import L1, L2, L3, JointAngles

if TYPE_CHECKING:
    from .world import ArmGeometry

# 舵机一格 0.24°，diag 保留 0.1°。终点额外留 5 mm，避免下一帧回读舍入进保护区。
SETTLE_MARGIN_CM = .5


@lru_cache(maxsize=32)
def illumination_guard(geometry: ArmGeometry):
    """自动运动额外预留测量误差。手动检查和实际外形显示仍使用原 CAD 尺寸。"""
    guard = geometry.shade
    if guard and geometry.illumination_shade_margin_cm:
        return replace(guard, clearance_cm=guard.clearance_cm+geometry.illumination_shade_margin_cm)
    return guard


@dataclass(frozen=True)
class Riser:
    """桌面上的矩形垫座。长轴方向从转轴指向盒中心，0° 朝 +X。"""

    length_cm: float
    width_cm: float
    height_cm: float
    center_offset_cm: float
    yaw_deg: float

    def __post_init__(self):
        if (not all(map(math.isfinite, vars(self).values()))
                or min(self.length_cm, self.width_cm, self.height_cm) <= 0
                or not 0 <= self.center_offset_cm < self.length_cm / 2):
            raise ValueError("垫座尺寸或转轴偏移无效")

    def projection(self, yaw):
        """沿当前臂向的水平投影，返回中心和半宽。yaw 用弧度。"""
        delta = yaw - math.radians(self.yaw_deg)
        c = math.cos(delta)
        radius = (self.length_cm*abs(c) + self.width_cm*abs(math.sin(delta))) / 2
        return self.center_offset_cm*c, radius

    @property
    def corner_radius(self):
        return math.hypot(self.length_cm/2 + self.center_offset_cm, self.width_cm/2)


@dataclass(frozen=True)
class ShadeGuard:
    """灯罩是沿光轴向前展开的圆台，底座按以转轴为中心的竖直圆柱估算。

    以光源为轴向零点，小口在 -back_cm 处，大口在 +length_cm 处。
    """

    radius_cm: float
    length_cm: float
    base_radius_cm: float
    base_height_cm: float
    clearance_cm: float
    min_height_cm: float
    rear_radius_cm: float
    back_cm: float
    riser: Riser | None = None

    def __post_init__(self):
        for name, value in vars(self).items():
            if name == "riser":
                if value is not None and (not isinstance(value, Riser) or value.height_cm >= self.base_height_cm):
                    raise ValueError("垫座高度应低于含垫座的底座总高")
                continue
            if not math.isfinite(value) or value < 0 or (value == 0 and name != "clearance_cm"):
                raise ValueError(f"灯罩或底座尺寸配置无效 {name}={value}")

    def _bottom(self, z, s, c):
        return min(z - self.back_cm*s - self.rear_radius_cm*abs(c),
                   z + self.length_cm*s - self.radius_cm*abs(c))

    def lowest_z(self, z: float, pitch: float) -> float:
        """给定光源高度与俯仰角，返回灯罩最低点离桌高度，未扣除预留间隙。"""
        a = math.radians(pitch)
        return self._bottom(z, math.sin(a), math.cos(a))

    def _rect_gap(self, r, z, s, c, width, height):
        """径向竖直平面中的分离距离下界。r、z 相对于投影矩形中心，宽高取半长。"""
        front, rear = self.length_cm, -self.back_cm
        big, small = self.radius_cm, self.rear_radius_cm
        # 径向截面为梯形和矩形。先检查竖直、水平和光轴三个分离轴。
        u, v = r*c + z*s, -r*s + z*c
        left = min(r + rear*c - small*abs(s), r + front*c - big*abs(s))
        right = max(r + rear*c + small*abs(s), r + front*c + big*abs(s))
        base = max(self._bottom(z, s, c) - height, self._bottom(-z, -s, c) - height,
                   left - width, -right - width,
                   max(u+rear, -u-front) - width*abs(c) - height*abs(s))
        # 两条斜边的法向在灯罩局部坐标内分别为 (-k, ±1)，归一化后间隙单位为 cm。
        k = (big - small) / (front - rear)
        scale = math.hypot(1, k)
        lo = min(-k*rear - small, -k*front - big)
        hi = -k*rear + small
        for sign in (-1, 1):
            center = sign*v - k*u
            support = width*abs(k*c + sign*s) + height*abs(sign*c - k*s)
            base = max(base, (max(center + lo, -center - hi) - support) / scale)
        return base

    def _gap(self, r, z, s, c, yaw):
        """按实际底座角投影固定的盒子。忽略横向分离只会保守地缩小允许范围。"""
        desk = self._bottom(z, s, c)
        if desk <= self.clearance_cm:
            return desk - self.clearance_cm
        bottom = self.riser.height_cm if self.riser else 0.
        half = (self.base_height_cm - bottom) / 2
        base = self._rect_gap(r, z-bottom-half, s, c, self.base_radius_cm, half)
        gap = min(desk, base)
        if self.riser:
            center, width = self.riser.projection(yaw)
            box = self._rect_gap(r-center, z-bottom/2, s, c, width, bottom/2)
            gap = min(gap, box)
        return gap - self.clearance_cm

    def clear(self, r: float, z: float, pitch: float, *, extra_cm: float = 0.0,
              base_deg: float = 0.0) -> bool:
        """r 为光源在底座朝向上的有符号投影。extra_cm 为附加物理间隙。"""
        if not all(map(math.isfinite, (r, z, pitch, extra_cm, base_deg))) or extra_cm < 0:
            return False
        a = math.radians(pitch)
        return (z >= self.min_height_cm
                and self._gap(r, z, math.sin(a), math.cos(a), math.radians(base_deg)) > extra_cm)

    @staticmethod
    def _angles(j):
        b = j.shoulder + j.elbow
        return math.radians(j.shoulder), math.radians(b), math.radians(b + j.wrist), math.radians(j.base)

    def _sample(self, a, b, c, yaw, length, geometry):
        c += math.radians(geometry.outlet_pitch_deg)
        sn, cs = math.sin(c), math.cos(c)
        r = L2*math.cos(a) + L3*math.cos(b) + length*cs - geometry.offset_cm*sn
        z = (geometry.h + L1 + L2*math.sin(a) + L3*math.sin(b)
             + length*sn + geometry.offset_cm*cs)
        return z, self._gap(r, z, sn, cs, yaw)

    def start_clear(self, start: JointAngles, geometry: ArmGeometry) -> bool:
        """检查当前位置的物理间隙，不要求已经达到规划高度。"""
        return (all(map(math.isfinite, start.as_list()))
                and self._sample(*self._angles(start), geometry.light_length, geometry)[1] > 0)

    def destination_clear(self, end: JointAngles, geometry: ArmGeometry) -> bool:
        """从协议逆解复核落点，手动位姿和预设也要避开垫高后的底座。"""
        z, gap = self._sample(*self._angles(end), geometry.light_length, geometry)
        return z >= self.min_height_cm and gap > SETTLE_MARGIN_CM

    def illumination_path(self, starts, end: JointAngles, geometry: ArmGeometry) -> bool:
        """检查指令终点与四轴偏差角点。额外姿态只用于计算，绝不下发。

        采样不代表任意角差下都安全，尤其不能代替实体自碰、卡滞和线缆检查。
        """
        if not self.destination_clear(end, geometry):
            return False
        error = geometry.illumination_joint_margin_deg
        corners = []
        if error:
            # 先测最容易压低灯罩的偏差，所有终点通过后再检查完整插值路径。
            for ds, de, dw, db in product((-error, error), repeat=4):
                j = JointAngles(end.base+db, end.shoulder+ds, end.elbow+de, end.wrist+dw)
                if not self.destination_clear(j, geometry):
                    return False
                corners.append(j)
        return all(self.safe_path(start, j, geometry)
                   for j in (end, *corners) for start in starts)

    def safe_path(self, start: JointAngles, end: JointAngles, geometry: ArmGeometry) -> bool:
        """按固件同步关节插值检查整段。低于规划下限的安全起点只允许向上恢复。"""
        if not all(map(math.isfinite, start.as_list() + end.as_list())):
            return False
        length, offset = geometry.light_length, geometry.offset_cm
        a0, b0, c0, yaw0 = self._angles(start)
        a1, b1, c1, yaw1 = self._angles(end)
        da, db, dc, dyaw = a1 - a0, b1 - b0, c1 - c0, yaw1 - yaw0
        # 时间归一化到 [0,1]。灯罩任一点相对腕轴的最大半径和速率上界。
        reach = max(math.hypot(length+self.length_cm, abs(offset)+self.radius_cm),
                    math.hypot(length-self.back_cm, abs(offset)+self.rear_radius_cm))
        speed = L2*abs(da) + L3*abs(db) + reach*abs(dc)
        if self.riser:
            # 在随臂旋转的投影平面中，盒角投影速度受最远角半径约束。
            speed += self.riser.corner_radius * abs(dyaw)
        # 出光口高度对插值进度的二阶导数绝对值上界。
        curvature = L2*da*da + L3*db*db + math.hypot(length, offset)*dc*dc

        def sample(t):
            return self._sample(a0+t*da, b0+t*db, c0+t*dc, yaw0+t*dyaw, length, geometry)

        z0, gap0 = sample(0)
        z1, gap1 = sample(1)
        if min(gap0, gap1) <= 0 or z1 < self.min_height_cm:
            return False
        segments = [(0.0, 1.0, z0, z1)]
        while segments:
            left, right, z_left, z_right = segments.pop()
            mid, span = (left + right)/2, right - left
            z, gap = sample(mid)
            if gap <= 0 or z < min(z_left, self.min_height_cm):
                return False
            # 高度曲线与端点连线相差至多 M·跨度²/8。斜率足够大时整段单调。
            bend = curvature * span * span
            height_ok = (min(z_left, z_right) - bend/8 >= self.min_height_cm
                         or z_right - z_left >= bend/2
                         or (z_right >= self.min_height_cm and z_left - z_right >= bend/2))
            if height_ok and gap > speed * span/2:
                continue
            if span <= 1/16384:  # 边界未能证明安全时拒绝下发
                return False
            segments.extend(((left, mid, z_left, z), (mid, right, z, z_right)))
        return True
