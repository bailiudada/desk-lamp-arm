"""在桌面系选出光口位姿。只在本地试算，最终只向设备下发一次。"""
from __future__ import annotations

import math
from functools import lru_cache
from itertools import product
from dataclasses import dataclass, replace

from tools.arm_viewer.kinematics import L2, L3, LIMITS, WorldPose, inverse, link4
from .shade import SETTLE_MARGIN_CM, illumination_guard
from .world import ArmGeometry, POSE_MAX_Z_CM

_PRECISE_MISS_CM = 0.2
_PREFERRED_LAMP_HEIGHT_CM = 24.0
_FLAT_ITEMS = {"手机", "cell phone", "书", "书本", "book"}


def desk_item(name, xyz, geometry):
    """仅针对本机桌面附近的扁平物品。空中物品和显式坐标不投影到桌面。"""
    return bool(geometry.shade and name.lower() in _FLAT_ITEMS and -2 <= xyz[2] <= 2)


def item_point(name, xyz, geometry):
    if desk_item(name, xyz, geometry) and xyz[2] < 0:
        return xyz[0], xyz[1], 0.0
    return xyz


@dataclass(frozen=True)
class Aim:
    pose: tuple[float, float, float, float]
    miss: float  # cm，照射用射线误差，光斑微调用平面误差，手动位姿用位置偏差。
    height_fallback: bool = False


def _limits(bounds, geometry=None):
    axes = ("x", "y", "z", "pitch")
    defaults = ((0, 37), (-37, 37), (10, POSE_MAX_Z_CM), (-77.3, 45))
    if geometry and geometry.shade:
        # 前半平面约束作用于底座方位和固件参考点，偏心光源可在其侧面越过 X=0。
        # 这是几何外包界。最终按固件逆解、协议舍入和灯罩路径判定可达性。
        side = abs(geometry.right_cm)
        reach = math.hypot(L2 + L3 + math.hypot(geometry.light_length, geometry.offset_cm), side)
        r = math.ceil(reach*10) / 10
        defaults = ((-side, r), (-r, r), defaults[2], (-90, 90))
    limits = tuple((max(d[0], bounds.get(k, d)[0]), min(d[1], bounds.get(k, d)[1]))
                   for k, d in zip(axes, defaults))
    if any(a > b for a, b in limits):
        raise ValueError("安全限位没有交集")
    return limits


def pose_ranges(bounds, geometry):
    """普通位姿和预设范围，不含手动扩展与自动照射的备用高度。"""
    return dict(zip(("x", "y", "z", "pitch"), _limits(bounds, geometry)))


def manual_ranges(bounds, geometry):
    """主面板、3D 单次手动下发专用。更低的用户限高及灯罩保护均优先。"""
    ranges = pose_ranges(bounds, geometry)
    if geometry and geometry.shade:
        low, high = ranges["z"]
        low = max(low, geometry.shade.min_height_cm)
        if geometry.manual_full_height and high == POSE_MAX_Z_CM:
            # 侧向偏心不贡献高度。这里仅计算外包界，实际还要按具体姿态验证。
            reach = L2 + L3 + math.hypot(geometry.light_length, geometry.offset_cm)
            high = math.floor((geometry.shoulder_height_cm + reach) * 10) / 10
        if low > high:
            raise ValueError("手动高度与灯罩安全范围没有交集")
        ranges["z"] = (low, high)
    return ranges


def validate_manual_pose(pose, bounds, geometry=None):
    """验证手动位姿的安全范围，保留请求值。"""
    if not all(map(math.isfinite, pose)):
        raise ValueError("位姿必须是有限数字")
    outside = [
        f"{axis}={value:g}（允许 {lo:g} 至 {hi:g}）"
        for axis, value, (lo, hi) in zip(("X", "Y", "Z", "俯仰"), pose, manual_ranges(bounds, geometry).values())
        if not lo <= value <= hi or not lo <= round(value, 1) <= hi
    ]
    if outside:
        raise ValueError("位姿超出安全范围：" + "、".join(outside))
    return tuple(round(value, 1) for value in pose)


def ik_error(result):
    """给出这个精确目标超限的所有关节，不替换用户的位姿。"""
    details = []
    if result.joints is not None:
        for name, label in (("base","底座"), ("shoulder","肩"), ("elbow","肘"), ("wrist","腕")):
            angle = getattr(result.joints, name)
            lo, hi = LIMITS[name]
            if not lo <= angle <= hi:
                details.append(f"{label}轴需 {angle:.1f}°（允许 {lo:g}° 至 {hi:g}°）")
    if not details:
        details.append({"TOO_CLOSE": "腕轴离肩轴过近", "OUT_OF_REACH": "腕轴超出臂展"}.get(
            result.status, "请修改目标参数"))
    return f"当前位姿无精确逆解（{result.status}），" + "、".join(details)


def manual_z_intervals(x, y, pitch, bounds, geometry):
    """按协议最小步长枚举静态可达 Z，保留不连续区间。此处不读设备或检查运动路径。"""
    ranges = manual_ranges(bounds, geometry)
    lo, hi = ranges["z"]
    limits = tuple(ranges.values())
    intervals = []
    last = None
    for i in range(math.ceil(lo*10), math.floor(hi*10)+1):
        pose = (round(x, 1), round(y, 1), i/10, round(pitch, 1))
        if not all(a <= v <= b for v, (a,b) in zip(pose, limits)) or not _reachable(pose, geometry, limits):
            continue
        if last is None or i != last + 1:
            intervals.append([i/10, i/10])
        else:
            intervals[-1][1] = i/10
        last = i
    return intervals


def _reachable(pose, geometry, limits):
    """按最终发送的一位小数校验固件逆解，以及偏心换算后的出光口安全范围。"""
    try:
        wire = geometry.wire_pose(pose)
    except ValueError:
        return False
    result = inverse(WorldPose(*wire))
    if not result.ok:
        return False
    if geometry.shade and not geometry.shade.destination_clear(result.joints, geometry):
        return False
    if geometry.eccentric:
        actual = geometry.desk_pose(wire)
        return all(lo <= round(v, 1) <= hi for v, (lo, hi) in zip(actual, limits))
    return True


class NoClearAim(ValueError):
    """无法安全照射时保持当前姿态，不回落到普通位姿搜索。"""


def illumination_fallback_limits(geometry, limits):
    """仅启用有灯罩保护的显式备用高度。保留用户收窄的 Z 上限。"""
    cap = geometry.illumination_fallback_z_cm
    if not geometry.shade or cap is None or limits[2][1] != POSE_MAX_Z_CM:
        return None
    return limits[:2] + ((round(POSE_MAX_Z_CM + .1, 1), cap),) + limits[3:]


def _high_aim(goal, geometry, limits, *, starts=(), current=None, plane=False):
    """原范围内先完整搜索俯照和仰照，均无安全解才单独搜索上方区间。"""
    def search(region):
        return _find_aim(goal, geometry, region, starts=starts, current=current, plane=plane)

    best = search(limits)
    if best is not None:
        return best
    fallback = illumination_fallback_limits(geometry, limits)
    if fallback:
        best = search(fallback)
        if best is not None:
            return replace(best, height_fallback=True)
    raise NoClearAim("没有满足照准、高度和灯罩间隙的路径，保持原位，请将目标移远或抬高")


def _find_aim(goal, geometry, limits, *, starts, current, plane):
    """从高到低搜索真实出光口，优先向下照。每帧重新比较，不沿用上一帧的高度上限。"""
    x, y, z = goal
    guard = illumination_guard(geometry)
    side = geometry.right_cm
    if not all(map(math.isfinite, goal)):
        raise NoClearAim("照射目标必须是有限坐标")
    if guard and not all(guard.start_clear(j, geometry) for j in starts):
        raise NoClearAim("当前灯罩与桌面或底座间隙不足，暂停运动，请先检查实物")
    # 大口在光源前方，目标不能落在灯罩内。仅检查目标点，物体本身尺寸未知。
    min_distance = max(8, guard.length_cm + guard.clearance_cm) if guard else 8
    try:
        along, ux, uy = geometry.axis(x, y)
    except ValueError as exc:
        raise NoClearAim("目标贴近底座轴，无法安全照射") from exc
    if ux < -1e-7:
        raise NoClearAim("目标超出底座转角，保持原位")
    min_z = max(limits[2][0], guard.min_height_cm if guard else 0)
    max_z = limits[2][1]
    lo, hi = limits[3]
    length, offset = geometry.light_length, geometry.offset_cm
    shoulder = geometry.shoulder_height_cm
    max_r = min(along, L2 + L3 + math.hypot(length, offset) + .1)
    radii = {i/2 for i in range(1, math.ceil(2*max_r))}
    if max_r == along and (lo <= -90 or hi >= 90):
        radii.add(along)
    # 补入上一姿态附近的半径，避免细小移动导致肩肘两轴在不同解之间切换。
    if current is not None:
        old_r = math.sqrt(max(0, current[0]**2 + current[1]**2 - side**2))
        radii.update(old_r + j*.2 for j in range(-4, 5))
    rays = []
    for r in sorted(radii):
        if not 0 < r <= along:
            continue
        px, py = round(r*ux + side*uy, 1), round(r*uy - side*ux, 1)
        if limits[0][0] <= px <= limits[0][1] and limits[1][0] <= py <= limits[1][1]:
            rays.append((px, py, 0.0 if r == along else along - px*ux - py*uy))
    heights = {v/10 for v in range(math.floor(max_z*10), math.ceil(min_z*10)-1, -3)}
    heights.add(math.ceil(min_z*10)/10)
    if current is not None:
        heights.add(round(current[2], 1))
    best, score, peak = None, (math.inf, math.inf), None
    preferred = geometry.illumination_wrist_preference_deg
    # 先找向下的解。只有目标本身高于最低灯头高度，才考虑无法俯照的高处物体。
    for down in (True, False):
        if not down and z < min_z:
            break
        for pz in sorted(heights, reverse=True):
            if not min_z <= pz <= max_z or (pz > z) != down:
                continue
            if peak is not None and pz < peak - .9:
                break
            dz = z-pz
            for px, py, dx in rays:
                if dx < 0 or math.hypot(dx, dz) < min_distance - .1:
                    continue
                angle = round(math.degrees(math.atan2(dz, dx)), 1)
                if not lo <= angle <= hi:
                    continue
                # 先剔除腕轴高于最大臂展的候选，减少逐帧求逆解耗时。
                a = math.radians(angle)
                if guard and guard.lowest_z(pz, angle) + .05 <= guard.clearance_cm + SETTLE_MARGIN_CM:
                    continue
                if pz - offset*math.cos(a) - length*math.sin(a) > shoulder+L2+L3+.1:
                    continue
                p = px, py, pz, angle
                try:
                    wire = geometry.wire_pose(p)
                except ValueError:
                    continue
                result = inverse(WorldPose(*wire))
                if not result.ok:
                    continue
                # 避免以关节顶到止挡为代价追求最后几毫米高度。
                if guard and (abs(result.joints.wrist) > 89 or abs(result.joints.elbow) > 89):
                    continue
                actual = geometry.desk_pose(wire)
                if not all(l <= round(v,1) <= u for v,(l,u) in zip(actual, limits)):
                    continue
                if max_z > POSE_MAX_Z_CM and actual[2] > max_z:
                    continue
                ex, ey, ez, actual_pitch = actual
                a = math.radians(actual_pitch)
                beta = math.radians(result.joints.base)
                c, s = math.cos(beta), math.sin(beta)
                if guard and not guard.destination_clear(result.joints, geometry):
                    continue
                fwd, cross = (x-ex)*c+(y-ey)*s, (y-ey)*c-(x-ex)*s
                sa, ca = math.sin(a), math.cos(a)
                if fwd*ca+(z-ez)*sa < min_distance:
                    continue
                if plane:
                    if not sa or (z-ez)/sa <= 0:
                        continue
                    miss = math.hypot(cross, fwd - (z-ez)*ca/sa)
                else:
                    miss = math.hypot(cross, fwd*sa - (z-ez)*ca)
                if miss > .5:
                    continue
                # 只在本帧最高可行解下方 0.9 cm 内权衡，使连续性不会造成逐帧下沉。
                cost = -pz + miss
                if starts:
                    delta = max(abs(v-w) for v,w in zip(starts[0].as_list(), result.joints.as_list()))
                    cost += .06*delta
                if current is not None:
                    cost += min(.2, .04*abs(ex*c + ey*s - old_r))
                # 在同一高度带内优先使用现场验证过的腕角。高处及侧方目标仍可选其它安全解。
                w = result.joints.wrist
                distance = max(0., preferred[0]-w, w-preferred[1]) if preferred else 0.
                # 全都超出偏好区间时，避免为靠近边界零点几度而让肩肘大幅跳动。
                rank = (distance > 0., cost + .06*distance)
                if rank >= score:
                    continue
                if guard and not guard.illumination_path(starts, result.joints, geometry):
                    continue
                if peak is None:
                    peak = pz
                best, score = Aim(p, miss), rank
        if best:
            return best
    return None


def plan_pose(x, y, z, pitch, *, bounds, geometry=None, height=None, illuminate=True, excluded=(),
              starts=(), current=None):
    """照射时优先选择能照准且离桌较高的位姿，手动位姿优先保留原位置和俯仰。"""
    if geometry is None:
        geometry = ArmGeometry(float(height))
    if not all(map(math.isfinite, (x, y, z, pitch))):
        raise ValueError("位姿必须是有限数字")
    limits = _limits(bounds, geometry)
    if not illuminate:
        return _manual(x, y, z, pitch, geometry, limits, link4(), tuple(excluded))
    if geometry.shade or geometry.right_cm:
        return _high_aim((x,y,z), geometry, limits, starts=starts, current=current)
    return _search(x, y, z, pitch, geometry, limits, True)


@lru_cache(maxsize=512)
def _manual(x, y, z, pitch, geometry, limits, link_length, excluded):
    return _search(x, y, z, pitch, geometry, limits, False, excluded)


def _search(x, y, z, pitch, geometry, limits, illuminate, excluded=()):
    lo, hi = limits[3]
    if lo > hi:
        raise ValueError("没有可用俯仰范围")

    def legal(p):
        if p in excluded or not all(a <= v <= b for v, (a, b) in zip(p, limits)):
            return False
        return _reachable(p, geometry, limits)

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
    best, score = None, (math.inf, math.inf)
    zmin, zmax = limits[2]
    preferred_height = min(zmax, _PREFERRED_LAMP_HEIGHT_CM)
    if illuminate:
        score = (math.inf, math.inf, math.inf)
    heights = {float(i) for i in range(0, 61) if zmin <= i <= zmax}
    heights.update((round(zmin, 1), round(zmax, 1), round(min(zmax, max(zmin, z)), 1)))
    radii = [*range(1, 38), round(min(37, max(0, along)), 1)]
    # 第一遍沿目标射线反推灯头；无精确解时再扩大俯仰角搜索。
    def evaluate(p):
        if illuminate and geometry.eccentric:
            # 参考点舍入也会改变底座方位。按实际发出的射线估计误差，
            # 仍保留原始 D 请求供 DeviceLink 换算，避免二次舍入。
            try:
                p = geometry.desk_pose(geometry.wire_pose(p))
            except ValueError:
                return (math.inf, math.inf, math.inf), math.inf
        px, py, pz, angle = p
        dist = math.dist((x,y,z), p[:3])
        if not illuminate:
            return (dist, abs(angle-pitch)), dist
        if dist < 8:
            return (math.inf, math.inf, math.inf), dist
        az = math.atan2(py, px)
        a = math.radians(angle)
        horizontal = (x-px)*math.cos(az) + (y-py)*math.sin(az)
        forward = max(0, horizontal*math.cos(a) + (z-pz)*math.sin(a))
        miss = math.sqrt(max(0, dist*dist-forward*forward))
        cost = miss + 0.025*abs(dist-18) + 0.012*abs(angle-pitch)
        if miss <= _PRECISE_MISS_CM:
            # 只在已经照准的候选中抬高灯头，达到偏好高度后按原有代价择优。
            return (0, max(0.0, preferred_height - round(pz, 1)), cost), miss
        return (1, cost + (10 if forward == 0 else 0), miss), miss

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
        if best and (best.miss <= _PRECISE_MISS_CM if illuminate else best.miss == 0):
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
    if not illuminate or best.miss > _PRECISE_MISS_CM:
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


def spot_on_plane(pose, plane_z=0.0, *, geometry=None, measured=False):
    """桌面系光斑。传入待下发位姿时通过 geometry 模拟协议舍入，回读位姿直接用。"""
    if geometry is not None and geometry.eccentric and not measured:
        try:
            pose = geometry.desk_pose(geometry.wire_pose(pose))
        except ValueError:
            return None
    x, y, z, angle = pose
    r = math.hypot(x, y)
    if not r or not -90 <= angle <= 90 or angle == 0:
        return None
    shift = (plane_z - z) / math.tan(math.radians(angle))
    if shift <= 0:
        return None
    try:
        _, ux, uy = (geometry or ArmGeometry(0)).axis(x, y)
    except ValueError:
        return None
    return x + shift*ux, y + shift*uy, plane_z


def plan_spot(goal, current, *, bounds, geometry=None, height=None, local_only=False, starts=()):
    """优先只转底座和调整俯仰，减少微调引起的整臂跳动。"""
    x, y, z = goal
    if geometry is None:
        geometry = ArmGeometry(float(height))
    limits = _limits(bounds, geometry)
    if geometry.shade or geometry.right_cm:
        return _high_aim(goal, geometry, limits, starts=starts, current=current, plane=True)
    radius = math.hypot(*current[:2])
    yaw = min(math.pi/2, max(-math.pi/2, math.atan2(y, x)))
    c, s = math.cos(yaw), math.sin(yaw)
    target_r = x*c + y*s
    best, score = None, math.inf
    # 先保留半径与高度，再试邻近的小范围调整。按固件的一位小数精度复核落点。
    for span in (0, 1, 3):
        for dr, dz in product(range(-span, span+1), repeat=2):
            r = radius + dr
            pz = round(current[2]+dz, 1)
            if not 0 < r <= 37.1 or pz == z:
                continue
            px, py = round(c*r, 1), round(s*r, 1)
            angle = round(math.degrees(math.atan2(z-pz, target_r-math.hypot(px,py))), 1)
            p = px, py, pz, angle
            if not all(lo <= v <= hi for v, (lo,hi) in zip(p, limits)):
                continue
            hit = spot_on_plane(p, z, geometry=geometry)
            if not hit or math.dist(p[:3], goal) < 8:
                continue
            error = math.dist(hit, goal)
            cost = error + .025*math.hypot(dr,dz)
            if cost < score and _reachable(p, geometry, limits):
                best, score = Aim(p,error), cost
        if best and best.miss <= .12:
            return best
    if local_only:
        return best
    # 局部不可达时沿用全工作区搜索，比较同一平面上的误差。
    other = plan_pose(*goal, -40, geometry=geometry, bounds=bounds)
    hit = spot_on_plane(other.pose, z, geometry=geometry)
    if best and (not hit or best.miss <= math.dist(hit, goal)):
        return best
    return Aim(other.pose, math.dist(hit, goal) if hit else math.inf)


def plan_shift(origin, goal, current, *, bounds, geometry=None, height=None, starts=()):
    """目标越过底座附近的不可达区时，沿微调方向退回，避免突然向侧面扫动。"""
    def solve(point):
        return plan_spot(point, current, geometry=geometry, height=height, bounds=bounds, starts=starts)

    aim = solve(goal)
    hit = spot_on_plane(aim.pose, goal[2], geometry=geometry)
    fixed = 0 if origin[0] == goal[0] else 1
    if hit and abs(hit[fixed]-origin[fixed]) <= .2:
        return aim
    best = None
    low, high = 0., 1.
    for _ in range(7):
        factor = (low+high)/2
        point = tuple(v + (target-v)*factor for v,target in zip(origin,goal))
        trial = solve(point)
        landing = spot_on_plane(trial.pose, goal[2], geometry=geometry)
        if landing and trial.miss <= .2 and abs(landing[fixed]-origin[fixed]) <= .2:
            low = factor
            best = replace(trial, miss=math.dist(landing,goal))
        else:
            high = factor
    if not best:
        raise ValueError("光斑已到可调边界")
    return best
