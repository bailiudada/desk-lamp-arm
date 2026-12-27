"""在桌面系选出光口位姿。只在本地试算，最终只向设备下发一次。"""
from __future__ import annotations

import math
from functools import lru_cache
from itertools import product
from dataclasses import dataclass

from tools.arm_viewer.kinematics import WorldPose, inverse, link4
from .world import to_firmware_z


@dataclass(frozen=True)
class Aim:
    pose: tuple[float, float, float, float]
    miss: float  # cm，照射用射线误差，光斑微调用平面误差，手动位姿用位置偏差。


def _limits(bounds):
    axes = ("x", "y", "z", "pitch")
    defaults = ((0, 37), (-37, 37), (10, 34.2), (-77.3, 0))
    limits = tuple((max(d[0], bounds.get(k, d)[0]), min(d[1], bounds.get(k, d)[1]))
                   for k, d in zip(axes, defaults))
    if any(a > b for a, b in limits):
        raise ValueError("安全限位没有交集")
    return limits


def plan_pose(x, y, z, pitch, *, height, bounds, illuminate=True, excluded=()):
    """照射时最小化光轴偏差，手动位姿优先保留原位置和俯仰。"""
    if not all(map(math.isfinite, (x, y, z, pitch, height))):
        raise ValueError("位姿必须是有限数字")
    limits = _limits(bounds)
    if not illuminate:
        return _manual(x, y, z, pitch, height, limits, link4(), tuple(excluded))
    return _search(x, y, z, pitch, height, limits, True)


@lru_cache(maxsize=512)
def _manual(x, y, z, pitch, height, limits, link_length, excluded):
    return _search(x, y, z, pitch, height, limits, False, excluded)


def _search(x, y, z, pitch, height, limits, illuminate, excluded=()):
    lo, hi = max(-90, limits[3][0]), min(0, limits[3][1])
    if lo > hi:
        raise ValueError("没有可用俯仰范围")

    def legal(p):
        if p in excluded or not all(a <= v <= b for v, (a, b) in zip(p, limits)):
            return False
        # 以串口/TCP 最终发送的一位小数做逆解，避免舍入后越界。
        return inverse(WorldPose(p[0], p[1], round(to_firmware_z(p[2], height), 1), p[3])).ok

    requested = tuple(round(v, 1) for v in (x, y, z, pitch))
    if not illuminate:
        # 先保留位置，在协议 0.1 度精度下查找最近俯仰，强制限制在配置范围内。
        clipped = tuple(round(min(b, max(a, v)), 1)
                        for v, (a, b) in zip(requested, limits))
        if legal(clipped):
            return Aim(clipped, math.dist(clipped[:3], (x, y, z)))
        angles = (i / 10 for i in range(math.ceil(lo*10), math.floor(hi*10)+1))
        for angle in sorted(angles, key=lambda v: (abs(v-pitch), -v)):
            p = (*clipped[:3], angle)
            if legal(p):
                return Aim(p, math.dist(p[:3], (x, y, z)))

    # 底座只转到前半平面。侧后方目标取最接近的合法方位。
    yaw = max(-math.pi/2, min(math.pi/2, math.atan2(y, x)))
    c, s = math.cos(yaw), math.sin(yaw)
    along = x*c + y*s
    best, score = None, math.inf if illuminate else (math.inf, math.inf)
    zmin, zmax = limits[2]
    heights = {float(i) for i in range(0, 61) if zmin <= i <= zmax}
    heights.update((round(zmin, 1), round(zmax, 1), round(min(zmax, max(zmin, z)), 1)))
    radii = [*range(1, 38), round(min(37, max(0, along)), 1)]
    # 第一遍沿目标射线反推灯头；无精确解时再扩大俯仰角搜索。
    def evaluate(p):
        px, py, pz, angle = p
        dist = math.dist((x,y,z), p[:3])
        if not illuminate:
            return (dist, abs(angle-pitch)), dist
        if dist < 8:
            return math.inf, dist
        az = math.atan2(py, px)
        a = math.radians(angle)
        horizontal = (x-px)*math.cos(az) + (y-py)*math.sin(az)
        forward = max(0, horizontal*math.cos(a) + (z-pz)*math.sin(a))
        miss = math.sqrt(max(0, dist*dist-forward*forward))
        cost = miss + 0.025*abs(dist-18) + 0.012*abs(angle-pitch)
        return cost + (10 if forward == 0 else 0), miss

    for relaxed in (False, True):
        for r in radii:
            px, py = round(r*c, 1), round(r*s, 1)
            # 设备按舍入后的 x/y 反求底座角。
            azimuth = math.atan2(py, px)
            ux, uy = math.cos(azimuth), math.sin(azimuth)
            for pz in sorted(heights):
                dx, dy, dz = x-px, y-py, z-pz
                dist = math.hypot(dx, dy, dz)
                if illuminate and dist < 8:
                    continue
                horizontal = dx*ux + dy*uy
                ideal = math.degrees(math.atan2(dz, horizontal)) if illuminate else pitch
                angles = (range(math.ceil(lo), math.floor(hi)+1, 3) if relaxed
                          else (round(min(hi, max(lo, ideal)), 1),))
                for angle in angles:
                    p = (px, py, pz, float(angle))
                    cost, miss = evaluate(p)
                    if cost < score and legal(p):
                        best, score = Aim(p, miss), cost
        if best and (best.miss < 0.2 if illuminate else best.miss == 0):
            break
    if best is None:
        # 配置缩窄后，沿目标方向可能找不到解。改在整个允许空间内试算。
        def grid(i, step, desired):
            a, b = limits[i]
            return sorted({round(a,1),round(b,1),round(min(b,max(a,desired)),1),
                           *range(math.ceil(a),math.floor(b)+1,step)})
        for p in product(grid(0,3,x), grid(1,4,y), grid(2,3,z), grid(3,5,pitch)):
            cost, miss = evaluate(p)
            if cost < score and legal(p):
                best, score = Aim(p, miss), cost
    if best is None:
        raise ValueError("设定的限位内未找到可达位姿，未发送运动指令")
    # 在粗略解周围按实际协议精度微调，减少边缘处的光轴偏差。
    if not illuminate or best.miss > 0.2:
        for step in (0.5, 0.2, 0.1):
            for _ in range(5):
                center = best.pose
                for shift in product((-step, 0, step), repeat=4):
                    p = tuple(round(v+d,1) for v,d in zip(center, shift))
                    cost, miss = evaluate(p)
                    if cost < score and legal(p):
                        best, score = Aim(p, miss), cost
                if best.pose == center:
                    break
    return best


def spot_on_plane(pose, plane_z=0.0):
    """光口位姿和交点均为桌面系。只计算射线前方的交点。"""
    x, y, z, angle = pose
    r = math.hypot(x, y)
    if not r or not -90 <= angle < 0 or z <= plane_z:
        return None
    scale = 1 + (z-plane_z) / (r * math.tan(math.radians(-angle)))
    return x*scale, y*scale, plane_z


def plan_spot(goal, current, *, height, bounds):
    """优先只转底座和调整俯仰，减少微调引起的整臂跳动。"""
    x, y, z = goal
    limits = _limits(bounds)
    radius = math.hypot(*current[:2])
    target_r = math.hypot(x, y)
    yaw = min(math.pi/2, max(-math.pi/2, math.atan2(y, x)))
    c, s = math.cos(yaw), math.sin(yaw)
    best, score = None, math.inf
    # 先保留半径与高度，再试邻近的小范围调整。按固件的一位小数精度复核落点。
    for span in (0, 1, 3):
        for dr, dz in product(range(-span, span+1), repeat=2):
            r = radius + dr
            pz = round(current[2]+dz, 1)
            if not 0 < r <= 37.1 or pz <= z:
                continue
            px, py = round(c*r, 1), round(s*r, 1)
            angle = round(math.degrees(math.atan2(z-pz, target_r-math.hypot(px,py))), 1)
            p = px, py, pz, angle
            if not all(lo <= v <= hi for v, (lo,hi) in zip(p, limits)):
                continue
            hit = spot_on_plane(p, z)
            if not hit or math.dist(p[:3], goal) < 8:
                continue
            error = math.dist(hit, goal)
            cost = error + .025*math.hypot(dr,dz)
            if cost < score and inverse(WorldPose(px,py,round(to_firmware_z(pz,height),1),angle)).ok:
                best, score = Aim(p,error), cost
        if best and best.miss <= .12:
            return best
    # 局部不可达时沿用全工作区搜索，比较同一平面上的误差。
    other = plan_pose(*goal, -40, height=height, bounds=bounds)
    hit = spot_on_plane(other.pose, z)
    if best and (not hit or best.miss <= math.dist(hit, goal)):
        return best
    return Aim(other.pose, math.dist(hit, goal) if hit else math.inf)


def plan_shift(origin, goal, current, *, height, bounds):
    """目标越过底座附近的不可达区时，沿微调方向退回，避免突然向侧面扫动。"""
    def solve(point):
        return plan_spot(point, current, height=height, bounds=bounds)

    aim = solve(goal)
    hit = spot_on_plane(aim.pose, goal[2])
    fixed = 0 if origin[0] == goal[0] else 1
    if hit and abs(hit[fixed]-origin[fixed]) <= .2:
        return aim
    best = None
    low, high = 0., 1.
    for _ in range(7):
        factor = (low+high)/2
        point = tuple(v + (target-v)*factor for v,target in zip(origin,goal))
        trial = solve(point)
        landing = spot_on_plane(trial.pose, goal[2])
        if landing and trial.miss <= .2 and abs(landing[fixed]-origin[fixed]) <= .2:
            low = factor
            best = Aim(trial.pose, math.dist(landing,goal))
        else:
            high = factor
    if not best:
        raise ValueError("光斑已到可调边界")
    return best
