"""从静止测量与跟踪日志交叉校验末端安装。只读离线工具，不连接主控、不改配置。"""
from __future__ import annotations

import argparse
from dataclasses import replace
import json
import math
from pathlib import Path
import re
from statistics import median

from lamp_host.config import settings
from lamp_host.world import ArmGeometry
from tools.arm_viewer.kinematics import JointAngles, L2, L3, forward, within_limits


def wrist_point(g, joints):
    """沿底座当前方向的径向位置以及腕轴离桌高度。"""
    s = math.radians(joints.shoulder)
    e = s + math.radians(joints.elbow)
    return (L2*math.cos(s) + L3*math.cos(e),
            g.shoulder_height_cm + L2*math.sin(s) + L3*math.sin(e))


def fit_side_view(g, joints, x, z, low, high, length, *, wrist=None):
    """用侧视测量估算刚性灯头参数。X 从转轴沿底座当前方向量取。"""
    if (not within_limits(joints)[0] or
            not all(map(math.isfinite, [*joints.as_list(), x, z, low, high, length]))
            or length <= 0 or low >= high or abs((low+high)/2-z) > length):
        raise ValueError("请核对关节角、两口高度及两口的轴向距离")
    alpha = math.asin(((low+high)/2 - z)/length)
    cx, cz = wrist or wrist_point(g, joints)
    dx, dz = x-cx, z-cz
    c, sn = math.cos(alpha), math.sin(alpha)
    return replace(g, outlet_length_cm=dx*c + dz*sn, offset_cm=dz*c - dx*sn,
                   outlet_pitch_deg=math.degrees(alpha) - forward(joints).pitch)


def light_pose(g, j):
    p = forward(j)
    return g.desk_pose((p.x, p.y, p.z, p.pitch), base_deg=j.base)


def beam_from_boards(g, j, near, far):
    """两块竖板的 (X, Z) → 光束安装角和腕轴到光线的有符号垂距。

    假定无额外水平偏角。两个点不能确定光源在线上的位置，也不能确定灯罩朝向。
    """
    if (not all(map(math.isfinite, (*j.as_list(), *near, *far)))
            or not within_limits(j)[0] or abs(j.base) >= 89
            or far[0] <= near[0] or min(near[1], far[1]) < 0):
        raise ValueError("需要有效的实测关节角、由近及远的两块竖板及非负离桌高度")
    beta = math.radians(j.base)
    x0 = g.right_cm * math.sin(beta)
    r1, r2 = ((x-x0)/math.cos(beta) for x in (near[0], far[0]))
    alpha = math.atan2(far[1]-near[1], r2-r1)
    r, z = wrist_point(g, j)
    offset = (near[1]-z)*math.cos(alpha) - (r1-r)*math.sin(alpha)
    return math.degrees(alpha) - forward(j).pitch, offset


def beam_floor_x(g, j, mounting_deg, offset):
    """绕腕轴旋转已测光线，预测与桌面的交点。此处不需要假定光源的轴向长度。"""
    pitch = forward(j).pitch + mounting_deg
    if not -90 <= pitch < 0:
        return None
    r, z = wrist_point(g, j)
    a, b = math.radians(pitch), math.radians(j.base)
    radial = r - (z*math.cos(a) + offset)/math.sin(a)
    return radial*math.cos(b) + g.right_cm*math.sin(b)


def mount_from_floor_x(g, j, x, offset):
    """实测落点 X 和给定法向偏移 → 当前姿态的等效安装角。仅限向前俯照。

    桌面点与腕轴的相对矢量在光轴法线上的投影为 offset。光源沿轴长度在此消去。
    """
    if (not all(map(math.isfinite, (*j.as_list(), x, offset))) or
            not within_limits(j)[0] or abs(j.base) >= 89):
        raise ValueError("请核对关节与桌面落点，底座接近侧向时不能仅凭 X 推算俯仰")
    b = math.radians(j.base)
    r, z = wrist_point(g, j)
    dr = (x - g.right_cm*math.sin(b))/math.cos(b) - r
    distance = math.hypot(dr, z)
    if z <= 0 or distance <= abs(offset):
        raise ValueError("腕轴或落点与法向偏移不相容")
    alpha = -math.atan2(z, dr) - math.asin(offset/distance)
    if not -math.pi/2 <= alpha < 0 or dr*math.cos(alpha)-z*math.sin(alpha) <= g.light_length:
        raise ValueError("落点没有位于灯头前方的有效俯照解")
    return math.degrees(alpha) - forward(j).pitch


def outlet_and_spot(g, j, center, spot_x):
    """由同一静止姿态下的小口 (X, Z) 与桌面光斑 X 求局部光线。

    假设光束经过小口中心且无额外左右偏角。三个长度从转轴和原桌面量起。
    只返回测量结果，不把光束方向自动赋给防撞用的灯罩模型。
    """
    x, z = center
    if (not all(map(math.isfinite, (*j.as_list(), x, z, spot_x)))
            or not within_limits(j)[0] or abs(j.base) >= 89 or z <= 0 or spot_x <= x):
        raise ValueError("需要有效的回读、小口高度和位于小口前方的桌面光斑")
    b = math.radians(j.base)
    a = math.atan2(-z, (spot_x-x)/math.cos(b))
    rc, zc = wrist_point(g, j)
    dr = (x-g.right_cm*math.sin(b))/math.cos(b) - rc
    dz = z-zc
    length = dr*math.cos(a) + dz*math.sin(a)
    offset = dz*math.cos(a) - dr*math.sin(a)
    return math.degrees(a), math.degrees(a)-forward(j).pitch, length, offset


def fit_two_desks(g, observations):
    """等权试算两组桌面实测。先将腕轴到小口的矢量转入同一坐标系再平均。"""
    if len(observations) != 2:
        raise ValueError("需要两组独立桌面姿态")
    data = [outlet_and_spot(g, *sample) for sample in observations]
    # 同一灯头的两次安装角在同一分支，差值过大时不可直接取角度算术平均。
    if abs(data[0][1] - data[1][1]) >= 90:
        raise ValueError("两次安装角不相容")
    mount = (data[0][1]+data[1][1])/2
    l, d = 0., 0.
    for _, angle, length, offset in data:
        a = math.radians(angle-mount)
        l += (length*math.cos(a) - offset*math.sin(a))/2
        d += (length*math.sin(a) + offset*math.cos(a))/2
    return replace(g, outlet_pitch_deg=mount, outlet_length_cm=l, offset_cm=d)


def fit_assumed_level(g, home, center, level, height):
    """仅用于离线比较。假设第二姿态水平，分别保留两次测量给出的法向偏移。

    回零中心给出局部轴向长度。水平时高度不约束轴向长度，故只用来估计法向偏移。
    两次估计等权，不把肉眼判断当作精确的光轴标定。
    """
    x, z = center
    if (not all(map(math.isfinite, (*home.as_list(), *level.as_list(), x, z, height)))
            or not within_limits(home)[0] or not within_limits(level)[0]
            or abs(home.base) >= 89 or min(z, height) <= 0):
        raise ValueError("请核对两次编码器读数和光源中心坐标")
    b = math.radians(home.base)
    rc, zc = wrist_point(g, home)
    dr = (x - g.right_cm*math.sin(b))/math.cos(b) - rc
    dz = z-zc
    mount = -forward(level).pitch
    a = math.radians(forward(home).pitch + mount)
    length = dr*math.cos(a) + dz*math.sin(a)
    d_home = dz*math.cos(a) - dr*math.sin(a)
    d_level = height - wrist_point(g, level)[1]
    trial = replace(g, outlet_length_cm=length, outlet_pitch_deg=mount,
                    offset_cm=(d_home+d_level)/2)
    return trial, d_home, d_level


def read_joints(log, item):
    # 仅提取具名目标对应的四轴实测值。不能把 EVT 或指令角当作编码器记录。
    pattern = re.compile(r"TRACK " + re.escape(item) + r" 编码器估算，.*?实测关节 (\[[^\]]+\])")
    for line in log.read_text(encoding="utf-8").splitlines():
        m = pattern.search(line)
        if not m:
            continue
        data = json.loads(m[1])
        if len(data) != 4 or not all(type(v) in (int, float) and math.isfinite(v) for v in data):
            raise ValueError("关节回读应包含四个有限角度")
        j = JointAngles(*data)
        if not within_limits(j)[0]:
            raise ValueError("日志中的关节角超出范围")
        yield j


def predict(g, samples):
    """按每个样本的实测底座角投到桌面，同时独立核对当时的灯罩间隙。"""
    spots, blocked = [], 0
    for j in samples:
        x, _, z, pitch = light_pose(g, j)
        if -90 <= pitch < 0 and z > 0:
            spots.append(x - z*math.cos(math.radians(j.base))/math.tan(math.radians(pitch)))
        if g.shade and not g.shade.start_clear(j, g):
            blocked += 1
    return spots, blocked


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--cfg", default="config/settings.hotspot.yaml")
    ap.add_argument("--log", type=Path, required=True, help="同一静止实验的面板日志")
    ap.add_argument("--item", default="手机")
    ap.add_argument("--joints", nargs=4, type=float, default=JointAngles().as_list(),
                    help="测量小圆时底座、肩、肘、腕的实测角，默认用名义回零角")
    ap.add_argument("--center", type=float, nargs=2, required=True, metavar=("X", "Z"))
    ap.add_argument("--rim", type=float, nargs=2, required=True, metavar=("LOW", "HIGH"))
    dist = ap.add_mutually_exclusive_group(required=True)
    dist.add_argument("--length", type=float, help="两口中心沿光轴距离 cm")
    dist.add_argument("--forward", type=float, help="大口中心比小口中心向前多出的水平距离 cm")
    ap.add_argument("--wrist", nargs=2, type=float, metavar=("X", "Z"), help="腕轴实测位置 cm")
    ap.add_argument("--spot-x", type=float, required=True, help="从转轴量到桌面光斑的 X，cm")
    args = ap.parse_args()
    try:
        g = ArmGeometry.from_config(settings.load(args.cfg))
        j = JointAngles(*args.joints)
        length = args.length
        if args.forward is not None:
            if args.forward <= 0:
                raise ValueError("大口中心应位于小口中心前方")
            length = math.hypot(args.forward, sum(args.rim)/2-args.center[1])
        candidate = fit_side_view(g, j, *args.center, *args.rim, length, wrist=args.wrist)
        samples = list(read_joints(args.log, args.item))
        if not samples or not math.isfinite(args.spot_x):
            raise ValueError("没有实测关节记录或落点无效")
    except (ValueError, OSError) as exc:
        ap.error(str(exc))
    print(f"仅离线核对，参考关节 {args.joints}，{len(samples)} 组编码器记录")
    cx, cz = wrist_point(g, j)
    print(f"腕轴模型 X={cx:.2f} Z={cz:.2f} cm，两口轴向距离 {length:.2f} cm")
    if args.wrist:
        print(f"腕轴实测减模型 ΔX={args.wrist[0]-cx:+.2f} ΔZ={args.wrist[1]-cz:+.2f} cm。"
              "下列假设只拟合灯头，不校正腕轴之前的连杆。")
    for name, model in (("当前配置", g), ("侧视假设", candidate)):
        x, _, z, pitch = light_pose(model, j)
        print(f"{name}   参考姿态光源 X={x:.2f} Z={z:.2f} cm，俯仰 {pitch:.1f}°")
        print(f"  腕轴至光源轴向 {model.light_length:.2f} cm，法向 {model.offset_cm:+.2f} cm，"
              f"光轴安装角 {model.outlet_pitch_deg:+.1f}°")
        xs, blocked = predict(model, samples)
        if xs:
            print(f"  桌面光斑 X 中位 {median(xs):.2f} cm，范围 {min(xs):.2f}–{max(xs):.2f}，"
                  f"相对实测差 {median(xs)-args.spot_x:+.2f} cm")
        print(f"  无桌面交点 {len(samples)-len(xs)} 组，静态间隙检查未通过 {blocked} 组")
    print("只比较同一静止位置的日志。侧视假设需要独立姿态验证，不自动用于控制。")


if __name__ == "__main__":
    main()
