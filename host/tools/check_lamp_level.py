"""本机近水平和桌面光斑的独立单次校验。默认离线，不改变标定、限位或灯光。"""
from __future__ import annotations

import argparse
from dataclasses import replace
import errno
from itertools import product
import math
from pathlib import Path
import socket
from statistics import median
import time

from lamp_host.config import settings
from lamp_host.link.device_link import DeviceLink, ReconnectingTcpTransport
from lamp_host.world import ArmGeometry
from tools.arm_viewer.kinematics import JointAngles, forward, within_limits
from tools.check_lamp_geometry import (beam_floor_x, beam_from_boards, fit_assumed_level,
                                       fit_side_view, fit_two_desks, light_pose, mount_from_floor_x, outlet_and_spot,
                                       predict, read_joints)


HOME = JointAngles()
LEVEL = replace(HOME, wrist=-23.5)
# 留作离线对照。考虑三轴同时偏低的情形后，实机只尝试俯角较小的姿态。
REFERENCE = replace(LEVEL, base=3.8, shoulder=60, elbow=-66.8)
DESK = replace(REFERENCE, elbow=-59)
MID = replace(DESK, elbow=-30, wrist=-50)
MOVE_MS = 5000
DESK_MS = 8000
MID_MS = 10000


def _level_fit(g):
    start = JointAngles(.5, 89, -45.4, -2.2)
    end = JointAngles(.7, 89, -45.6, -23.5)
    return start, end, fit_assumed_level(g, start, (8, 46), end, 43)


def _legacy(g):
    """保留校验当日的旧模型用于历史复算及额外碰撞复核，不写回运行配置。"""
    return replace(g, outlet_length_cm=None, outlet_pitch_deg=0., offset_cm=4.)


def compare_recording(g, log):
    """离线复盘本机两次静止姿态。"""
    start, end, (trial, d0, d1) = _level_fit(g)
    recorded = list(read_joints(log, "手机"))
    if not recorded:
        raise ValueError("日志缺少手机编码器记录")
    print("仅离线复盘。第二姿态目测近水平，未实测光线方向。")
    print(f"法向偏移分别为 {d0:.2f} 和 {d1:.2f} cm，差 {abs(d0-d1):.2f} cm。"
          f"等权试算 l={trial.light_length:.2f}，d={trial.offset_cm:.2f} cm，"
          f"安装角 {trial.outlet_pitch_deg:+.1f}°。")
    for name, j in (("回零", start), ("近水平", end)):
        x, _, z, pitch = light_pose(trial, j)
        print(f"{name}试算 X={x:.2f} Z={z:.2f} cm，俯仰 {pitch:+.1f}°")
    # 固定腕角，改变肩肘来区分模型。只比较投影，不发指令、不自动回到历史姿态。
    for name, model in (("现场配置", g), ("历史长灯头", _legacy(g)),
                        ("按回零高度", replace(trial, offset_cm=d0)),
                        ("按近水平高度", replace(trial, offset_cm=d1)), ("等权试算", trial)):
        hits, blocked = predict(model, recorded)
        x = f"{median(hits):.2f}" if hits else "无交点"
        future, _ = predict(model, [REFERENCE])
        y = f"{future[0]:.2f}" if future else "无交点"
        print(f"{name}：历史桌面光斑 X 中位 {x} cm，静态间隙未通过 {blocked}/{len(recorded)}，"
              f"固定腕角的模拟姿态光斑 X={y} cm。")
    print("投影计算不能证明实际间隙或指向精度。未改配置、未连接主控。")


def compare_desk_spot(g, j, measured_x, log=None, center=None):
    """用实际回读校核落点，跨腕角比较时保持同一法向偏移，禁止自动写入拟合值。"""
    _, _, (trial, d0, d1) = _level_fit(g)
    print(f"离线复核，实测光斑 X≈{measured_x:g} cm，腕角 {j.wrist:+.1f}°。")
    _print_desk_predictions(g, j)
    samples = list(read_joints(log, "手机")) if log else []
    if log and not samples:
        raise ValueError("日志中没有手机编码器记录")
    if center:
        a, mount, length, offset = outlet_and_spot(g, j, center, measured_x)
        for name, model in (("现场配置", g), ("近水平估计", trial)):
            x, _, z, _ = light_pose(model, j)
            print(f"{name}预测小口 X={x:.2f} Z={z:.2f} cm，"
                  f"相对侧视测量 ΔX={x-center[0]:+.2f} ΔZ={z-center[1]:+.2f} cm。")
        print(f"按实测小口与光斑反算光束俯仰 {a:+.2f}°，本姿态等效安装角 {mount:+.2f}°，"
              f"腕轴到小口沿光束投影 {length:.2f} cm，法向偏移 {offset:+.2f} cm。")
        if samples:
            xs = [beam_floor_x(g, v, mount, offset) for v in samples]
            hits = [x for x in xs if x is not None]
            if hits:
                print(f"将这条光线按固定安装外推至历史手机记录，"
                      f"X 中位 {median(hits):.2f} cm（{len(hits)}/{len(xs)}）。")
    for d in (d1, trial.offset_cm, d0):
        mount = mount_from_floor_x(trial, j, measured_x, d)
        line = f"假设法向偏移 {d:.2f} cm，本姿态等效安装角 {mount:+.2f}°"
        if samples:
            xs = [beam_floor_x(trial, v, mount, d) for v in samples]
            hits = [x for x in xs if x is not None]
            if hits:
                line += f"，套用至历史手机记录，X 中位 {median(hits):.2f} cm（{len(hits)}/{len(xs)}）"
            else:
                line += "，历史记录无有效俯照交点"
        print(line)
    print("单个光斑只能约束当前方向，不能同时求出安装角、光源位置和腕轴传动比。未连接主控。")


def models(g):
    """保留 CAD 外轮廓。实测两口前伸量只用于推算罩轴，不用于缩小防撞尺寸。"""
    if not g.shade or not g.shade.riser:
        raise ValueError("缺少灯罩或垫座保护")
    yield g
    if _legacy(g) != g:
        yield _legacy(g)
    for dx in (11, 11.5, 12):
        yield fit_side_view(g, HOME, 8, 46, 40.5, 61.5, math.hypot(dx, 5), wrist=(6, 42))


def desk_models(g):
    yield from models(g)
    _, _, (trial, d0, d1) = _level_fit(g)
    yield trial
    yield replace(trial, offset_cm=d0)
    yield replace(trial, offset_cm=d1)
    # 额外采样目测位置、法向偏移及罩轴倾角的不确定性。只加严检查，不覆盖现场配置。
    for length, offset, mount in product((1.3, 3, 4.4), (1, 1.65, 3.8), (-24, -22, -19.9, -14)):
        yield replace(g, outlet_length_cm=length, offset_cm=offset, outlet_pitch_deg=mount)


def _desk_observation(g, x=45.5):
    j = JointAngles(3.4, 58.3, -60, -23.8)
    _, mount, length, d = outlet_and_spot(g, j, (18, 33), x)
    return replace(g, outlet_pitch_deg=mount, outlet_length_cm=length, offset_cm=d)


def _step_models(g, target):
    if target == LEVEL:
        yield from models(g)
        return
    yield from desk_models(g)
    if target == MID:
        for x in (43, 45.5, 48):
            yield _desk_observation(g, x)


def check_path(g, starts, target=LEVEL):
    for j in (*starts, target):
        if not all(map(math.isfinite, j.as_list())) or not within_limits(j)[0]:
            raise ValueError("角度无效或超出硬限位")
    for model in _step_models(g, target):
        guard = model.shade
        if not guard.destination_clear(target, model) or not all(
                guard.safe_path(j, target, model) for j in starts):
            raise ValueError("至少一种灯头模型的运动路径或终点间隙不足")
        if target in (DESK, MID):
            # 只检查偏差，不会向主控下发这些额外姿态。中间腕角同时采样底座误差。
            for db, ds, de, dw in product((-5, 0, 5) if target == MID else (0,),
                                          (-5, 0, 5), (-5, 0, 5), (-5, 0, 5)):
                perturbed = replace(target, base=target.base+db, shoulder=target.shoulder+ds,
                                    elbow=target.elbow+de, wrist=target.wrist+dw)
                if (not within_limits(perturbed)[0]
                        or not guard.destination_clear(perturbed, model)
                        or not all(guard.safe_path(j, perturbed, model) for j in starts)):
                    raise ValueError("考虑关节偏差后，灯罩间隙不足")


def _delta(a, b):
    return max(abs(x-y) for x, y in zip(a.as_list(), b.as_list()))


def _snapshot(link, expected):
    st = link.status()
    tokens = st.raw.split()
    if (not link.last_ok or st.arm != "IDLE" or not st.pose_known or st.action or st.busy
            or "action=-" not in tokens or "busy=no" not in tokens
            or not any(m in tokens for m in ("mode=idle", "mode=manual"))
            or st.l4 != 17.7 or "clients=1" not in st.net.split()):
        raise RuntimeError("未确认空闲、位姿、L4 或独占 TCP 连接，请检查面板和动作状态")
    soft, actual = link.illumination_start()
    print(f"指令角 {soft.as_list()}，编码器 {actual.as_list()}，"
          f"编码器推算固件俯仰 {forward(actual).pitch:+.1f}°", flush=True)
    if soft != expected or _delta(soft, actual) > 3:
        raise ValueError("指令角与预期不同，或编码器偏差超过 3°，请勿自动重试")
    return soft, actual


def _stable(link, expected):
    _, first = _snapshot(link, expected)
    time.sleep(.3)
    soft, actual = _snapshot(link, expected)
    if _delta(first, actual) > .5:
        raise ValueError("两次编码器回读相差超过 0.5°，未确认静止")
    return soft, actual


def _read_endpoint(link, target):
    """到位事件后检查稳定性。只追加查询，绝不补发动作或放宽起点检查。"""
    observations = []
    for i in range(6):
        if i:
            time.sleep(.35)
        _, actual = _snapshot(link, target)
        for model in _step_models(link.geometry, target):
            if not model.shade.destination_clear(actual, model):
                raise ValueError("实测终点间隙待核对，暂停使用")
        observations.append(actual.as_list())
        if i < 1:
            continue
        recent = observations[-3:]
        if all(max(axis)-min(axis) <= .5 for axis in zip(*recent)):
            return actual
        if i == 1:
            print("到位后回读仍有变化，只追加状态与编码器查询。", flush=True)
    raise ValueError("到位后编码器仍不稳定，请检查现场，勿重复下发")


def run_check(link, *, move=False):
    """只接受固定回零姿态，不自动回零、不改 ID2、不发送第二个运动目标。"""
    return _single_step(link, move, LEVEL)


def run_desk_check(link, *, move=False):
    """仅从近水平姿态出发，保持腕轴指令角，单次检验桌面光斑。"""
    return _single_step(link, move, DESK)


def run_mid_check(link, *, move=False):
    """从已验证的桌面姿态同步抬肘和压腕，绝不分开发送。"""
    return _single_step(link, move, MID)


def _watch_mid(link, events):
    deadline = time.monotonic() + MID_MS/1000 + 3
    variants = tuple(_step_models(link.geometry, MID))
    n, peak = 0, 0
    while time.monotonic() < deadline:
        state = link.status()
        if (not link.last_ok or state.arm not in ("MOVING", "IDLE") or not state.pose_known
                or "busy=no" not in state.raw.split() or "action=-" not in state.raw.split()
                or "clients=1" not in state.net.split() or state.mode not in ("idle", "manual")
                or "fault" in events):
            raise RuntimeError("中间腕角验证时状态或控制端异常")
        if state.arm == "IDLE":
            print(f"运动中编码器采样 {n} 次，单轴偏差最大 {peak:.1f}°。")
            return
        soft, real = link.motion_feedback()
        n += 1
        peak = max(peak, _delta(soft, real))
        t = (soft.elbow-DESK.elbow)/(MID.elbow-DESK.elbow)
        expected = replace(DESK, elbow=soft.elbow, wrist=DESK.wrist+t*(MID.wrist-DESK.wrist))
        if (not -.01 <= t <= 1.01 or _delta(soft, expected) > .25 or peak > 4
                or abs((real.elbow+real.wrist)-(soft.elbow+soft.wrist)) > 5
                or "fault" in events):
            raise RuntimeError("肘腕同步或编码器偏差异常")
        if any(not m.shade.destination_clear(real, m) for m in variants):
            raise RuntimeError("运动中灯罩间隙不足")
        time.sleep(.18)
    raise TimeoutError("等待中间腕角到位超时")


def _single_step(link, move, target):
    if target == MID:
        origin, ms = DESK, MID_MS
    elif target == DESK:
        origin, ms = LEVEL, DESK_MS
    elif target == LEVEL:
        origin, ms = HOME, MOVE_MS
    else:
        raise ValueError("未知校验姿态")
    with link.motion_sequence(timeout=0):
        soft, start = _stable(link, origin)
        check_path(link.geometry, (soft, start), target)
        if not move:
            print("双起点全路径检查通过，仅查询，未运动。")
            return
        events = []
        link.subscribe(lambda ev: events.append(ev.name))
        print(f"下发一次校验，目标 {target.as_list()}，{ms/1000:g} 秒。请保持安全距离。", flush=True)
        try:
            reply = link.joint(*target.as_list(), ms=ms)
            if not link.last_ok or not any(s.startswith("joint ACCEPTED") for s in reply):
                raise RuntimeError("未确认受理校验指令")
            if target == MID:
                _watch_mid(link, events)
            else:
                link.wait_idle(timeout=ms/1000 + 3)
            if "arm.arrived" not in events or "fault" in events:
                raise RuntimeError("缺少到位事件或检测到故障")
        except (Exception, KeyboardInterrupt):
            # 已经发出请求，失败时仅尝试停止，绝不重发运动指令。
            try:
                link.stop()
                if not link.last_ok:
                    print("主控未确认急停，请检查设备。", flush=True)
            except (RuntimeError, OSError):
                print("无法确认急停，请立即检查电源和设备。", flush=True)
            raise
        time.sleep(.5)
        end = _read_endpoint(link, target)
        print(f"已静止，腕轴实测变化 {end.wrist-start.wrist:+.1f}°，"
              f"固件总俯仰变化 {forward(end).pitch-forward(start).pitch:+.1f}°。"
              "不自动回零，请从侧面测光斑。")
        if target == MID:
            _print_mid_predictions(link.geometry, end)
        elif target == DESK:
            _print_desk_predictions(link.geometry, end)
        return end


def _print_mid_predictions(g, j):
    model = _desk_observation(g)
    # 0.72 仅是由两组旧数据提出、等待第三组检验的经验假设，不用于控制或替代防撞。
    for name, delta in (("固定安装", 0), ("腕角变化按 72% 计", -.28*(j.wrist+23.8))):
        x = beam_floor_x(model, j, model.outlet_pitch_deg+delta, model.offset_cm)
        if x is not None:
            print(f"{name}预测 X={x:.2f} cm，距盒前沿 {x-8:.2f} cm。")


def compare_mid_spot(g, j, measured_x, log=None, center=None):
    """检验两个预先给定的假设。旧手机记录参与了 0.72 假设的提出。"""
    dw = j.wrist + 23.8
    if abs(dw) < 5:
        raise ValueError("与上次桌面试验腕角过近，无法可靠估算角度变化")
    _print_mid_predictions(g, j)
    baseline = _desk_observation(g)
    for k in (1, .72):
        x = beam_floor_x(g, j, baseline.outlet_pitch_deg+(k-1)*dw, baseline.offset_cm)
        if x is None:
            raise ValueError("该假设没有向下的光线交点")
        print(f"比例 {k:g}，预测减实测 {x-measured_x:+.2f} cm。")
    slopes = []
    for x in (43, 45.5, 48):
        m = _desk_observation(g, x)
        mount = mount_from_floor_x(m, j, measured_x, m.offset_cm)
        slopes.append(1+(mount-m.outlet_pitch_deg)/dw)
    k = slopes[1]
    print(f"按上次光斑 X=45.5 cm 估计腕角变化比例约 {k:.3f}，"
          f"只改变上次读数至 X=43–48 cm，结果约 {min(slopes):.3f}–{max(slopes):.3f}。")
    samples = list(read_joints(log, "手机")) if log else []
    if log:
        xs = [beam_floor_x(g, v, baseline.outlet_pitch_deg+(k-1)*(v.wrist+23.8),
                           baseline.offset_cm) for v in samples]
        hits = [x for x in xs if x is not None]
        if hits:
            print(f"两次桌面结果外推到历史手机记录，X 中位 {median(hits):.2f} cm"
                  f"（{len(hits)}/{len(xs)}）。")
        else:
            print("历史记录无有效俯照交点。")
    print("仅离线比较。结果受光斑和小口测量、机械间隙等影响，不能直接作为舵机传动比。")
    if center:
        observations = [(JointAngles(3.4, 58.3, -60, -23.8), (18, 33), 45.5),
                        (j, center, measured_x)]
        fit = fit_two_desks(g, observations)
        x, _, z, _ = light_pose(baseline, j)
        print(f"上次数据独立预测本次小口 X={x:.2f} Z={z:.2f} cm，实测约 {center} cm。")
        print(f"两姿态等权拟合，安装角 {fit.outlet_pitch_deg:+.2f}°，"
              f"轴向投影 {fit.light_length:.2f} cm，法向偏移 {fit.offset_cm:+.2f} cm。")
        for v, _, spot in observations:
            x = beam_floor_x(fit, v, fit.outlet_pitch_deg, fit.offset_cm)
            if x is not None:
                print(f"拟合内腕角 {v.wrist:+.1f}°，X={x:.2f} cm，实测约 {spot:g} cm。")
        if log:
            hits, blocked = predict(fit, samples)
            if hits:
                print(f"固定安装拟合外推旧手机 X 中位 {median(hits):.2f} cm，"
                      f"{blocked}/{len(samples)} 组静态间隙未通过。")


def _print_desk_predictions(g, j):
    _, _, (trial, d0, d1) = _level_fit(g)
    for name, m in (("现场配置", g), ("历史长灯头", _legacy(g)), ("近水平等权估计", trial),
                    ("按回零高度", replace(trial, offset_cm=d0)),
                    ("按近水平高度", replace(trial, offset_cm=d1))):
        x = beam_floor_x(m, j, m.outlet_pitch_deg, m.offset_cm)
        if x is not None:
            print(f"{name}预测桌面光斑 X={x:.2f} cm，距盒子前沿 {x-8:.2f} cm。")


def _panel_closed(port):
    with socket.socket() as s:
        s.settimeout(3)
        result = s.connect_ex(("127.0.0.1", port))
    if result not in (errno.ECONNREFUSED, 10061):
        raise RuntimeError("面板仍在运行或无法确认已关闭，请先停止全部")


def main():
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    group = parser.add_mutually_exclusive_group()
    group.add_argument("--compare-recording", type=Path, metavar="LOG",
                       help="离线比较本次近水平测量与历史手机日志，不连接主控")
    group.add_argument("--desk-spot-x", type=float, metavar="X",
                       help="离线复核桌面光斑 X（从转轴量起，盒前沿距离加 8 cm），需 --encoders")
    group.add_argument("--inspect", action="store_true", help="查询主控和编码器，不运动")
    group.add_argument("--desk-preview", action="store_true", help="仅离线核对固定腕角的桌面验证")
    group.add_argument("--desk-inspect", action="store_true", help="只读主控并核对桌面验证路径")
    group.add_argument("--desk-readback", action="store_true", help="仅复查已到位的桌面校验姿态，禁止运动")
    group.add_argument("--desk-once", action="store_true",
                       help="已停止全部服务和串口控制、清场并备好断电，从近水平单次向桌面运动 8 秒")
    group.add_argument("--mid-preview", action="store_true", help="仅离线模拟中间腕角")
    group.add_argument("--mid-spot-x", type=float, metavar="X",
                       help="与第 1.6 节桌面结果离线对比，输入中间姿态从转轴量起的光斑 X 和 --encoders")
    group.add_argument("--mid-inspect", action="store_true", help="只读桌面起点并检查同步运动路径")
    group.add_argument("--mid-readback", action="store_true", help="只读中间腕角终点")
    group.add_argument("--mid-once", action="store_true",
                       help="已清场、停用其他控制、备好断电，从桌面姿态执行一次 10 秒同步运动")
    group.add_argument("--move-once", action="store_true",
                       help="已清场、停止全部服务和串口控制并备好断电，执行一次 5 秒校验")
    group.add_argument("--spots", nargs=2, type=float, metavar=("Z45", "Z85"),
                       help="离线输入 X=45、85 cm 两处竖板的光斑中心离桌高度 cm")
    parser.add_argument("--board-x", nargs=2, type=float, help="自定义近、远板相对转轴的 X，cm")
    parser.add_argument("--outlet", nargs=2, type=float, metavar=("X", "Z"),
                        help="同一姿态小口中心相对转轴的 X、相对原桌面的 Z，cm")
    parser.add_argument("--encoders", nargs=4, type=float, help="测量时底座、肩、肘、腕的回读值")
    parser.add_argument("--phone-log", type=Path, help="用实测光线回放手机编码器记录，仅读取日志")
    args = parser.parse_args()
    if args.outlet and args.desk_spot_x is None and args.mid_spot_x is None:
        parser.error("小口测量须与 --desk-spot-x 或 --mid-spot-x 一起使用")
    if args.board_x and not args.spots:
        parser.error("竖板位置须与 --spots 一起使用")
    observation = args.desk_spot_x is not None or args.mid_spot_x is not None
    if (args.encoders or args.phone_log) and not args.spots and not observation:
        parser.error("编码器和日志只用于离线分析光斑")
    if (args.phone_log or observation) and not args.encoders:
        parser.error("需要测量当时的 --encoders")
    cfg = settings.load(settings.DEFAULT_PATH.with_name("settings.hotspot.yaml"))
    g = ArmGeometry.from_config(cfg)
    if args.compare_recording is not None:
        compare_recording(g, args.compare_recording)
        return
    if args.desk_spot_x is not None:
        compare_desk_spot(g, JointAngles(*args.encoders), args.desk_spot_x, args.phone_log, args.outlet)
        return
    if args.mid_spot_x is not None:
        compare_mid_spot(g, JointAngles(*args.encoders), args.mid_spot_x, args.phone_log, args.outlet)
        return
    if args.spots:
        near, far = args.spots
        x1, x2 = args.board_x or (45, 85)
        if (not all(map(math.isfinite, (near, far, x1, x2))) or min(near, far) < 0 or x2 <= x1):
            parser.error("请按由近到远输入两块竖板的 X 与光斑离桌高度 cm")
        print(f"光斑高度变化 {far-near:+.2f} cm，XZ 平面实测光束俯仰 "
              f"{math.degrees(math.atan2(far-near, x2-x1)):+.2f}°。")
        if args.encoders:
            j = JointAngles(*args.encoders)
            angle, d = beam_from_boards(g, j, (x1, near), (x2, far))
            print(f"假设光束无额外左右偏角，俯仰安装角 {angle:+.2f}°，腕轴至光线法向偏移 {d:+.2f} cm。"
                  "只测得光线，未确定光源在光线上的位置或灯罩外形。")
            if args.phone_log:
                xs = [beam_floor_x(g, v, angle, d) for v in read_joints(args.phone_log, "手机")]
                hits = [x for x in xs if x is not None]
                if not hits:
                    parser.error("无可用的手机俯照记录")
                print(f"离线回放 {len(hits)}/{len(xs)} 组有效，桌面光斑 X 中位 {median(hits):.2f} cm。"
                      "此计算只预测光线，不代表这些姿态可安全执行。")
        return
    mid = args.mid_preview or args.mid_inspect or args.mid_once or args.mid_readback
    desk = args.desk_preview or args.desk_inspect or args.desk_once or args.desk_readback
    if mid:
        if args.mid_preview:
            check_path(g, (DESK,), MID)
            print("中间腕角仅离线模拟，未连接主控。")
            _print_mid_predictions(g, MID)
            return
    elif desk and not args.desk_readback:
        check_path(g, (LEVEL,), DESK)
        if args.desk_preview:
            print("仅离线模拟，从近水平出发，未连接主控。")
            _print_desk_predictions(g, DESK)
            return
    elif not desk:
        check_path(g, (HOME,))
        print(f"名义回零 → {LEVEL.as_list()}，固件总俯仰 {forward(LEVEL).pitch:+.1f}°。")
    if not (mid or desk or args.inspect or args.move_once):
        print("离线计算，未连接设备。")
        for m in models(g):
            print(f"安装角假设 {m.outlet_pitch_deg:+.2f}°，终点俯仰 {light_pose(m, LEVEL)[3]:+.2f}°")
        return
    _panel_closed(cfg["panel"]["port"])
    device = cfg["device"]
    transport = ReconnectingTcpTransport(device["host"], device["port"])
    # 连接中断后不得重连到可能已重启或被其他控制端接管的主控。
    transport.connect_allowed = lambda: not transport.ever_connected
    link = DeviceLink(transport, geometry=g, cmd_timeout=.8 if mid else 2)
    try:
        if args.mid_readback:
            with link.motion_sequence(timeout=0):
                _print_mid_predictions(g, _read_endpoint(link, MID))
        elif mid:
            run_mid_check(link, move=args.mid_once)
        elif args.desk_readback:
            with link.motion_sequence(timeout=0):
                _print_desk_predictions(g, _read_endpoint(link, DESK))
        elif desk:
            run_desk_check(link, move=args.desk_once)
        else:
            run_check(link, move=args.move_once)
    finally:
        link.close()


if __name__ == "__main__":
    try:
        main()
    except (ValueError, RuntimeError, OSError) as exc:
        raise SystemExit(f"校验中止，请先检查现场，勿直接重试。{exc}") from exc
