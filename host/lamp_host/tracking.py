"""每轮联调只锁定一个物品，使用本地视觉帧更新光轴。"""
from dataclasses import dataclass
import math
import time

from tools.arm_viewer.kinematics import WorldPose, forward, inverse
from .aim import NoClearAim, desk_item, item_point, plan_pose, plan_spot, plan_shift, spot_on_plane
from .vision.memory import EXCLUDED, coherent_motion
from .vision.statefile import read_detections

DIRECTIONS = {"left": (0, 1, "左"), "right": (0, -1, "右"),
              "forward": (1, 0, "前"), "backward": (-1, 0, "后")}

_TRACK_INTERVAL_S = 0.12
_RECOVERY_FRAMES = 3
_RECOVERY_TOLERANCE_CM = 3.0
_OBSERVATION_JUMP_CM = 8.0
_MAX_TARGET_STEP_CM = 5.0
_FEEDBACK_DELAY_S = .45


def _radial_shift(point, cm):
    """沿转轴到物品的水平连线微调，转到侧面后仍然向外或向内。"""
    x, y, z = point
    if not cm:
        return point
    r = math.hypot(x, y)
    if r == 0 or r + cm <= 0:
        raise NoClearAim("径向微调不能跨过转轴")
    return x + cm*x/r, y + cm*y/r, z


def _encoder_feedback(geometry, pose, goal, starts):
    """用静止时的关节回读预测光轴误差。光学安装、负载挠度、视觉偏差仍须实测。"""
    soft, real = starts
    expected = inverse(WorldPose(*geometry.wire_pose(pose)))
    if not expected.ok or any(abs(a-b) > .2 for a,b in
                              zip(soft.as_list(), expected.joints.as_list())):
        # 手动操作、回零或预设已改变姿态，不能和上次跟踪目标配对。
        return None
    ref = forward(real)
    tip = geometry.desk_pose((ref.x, ref.y, ref.z, ref.pitch), base_deg=real.base)
    x, y, z, pitch = tip
    yaw, a = math.radians(real.base), math.radians(pitch)
    c, s = math.cos(yaw), math.sin(yaw)
    ahead = (goal[0]-x)*c + (goal[1]-y)*s
    # 同一高度平面上比较距转轴的半径。在目标所处的竖直截面上再比较高度。
    # 平行、反向时没有前向交点，不能拿 0 代替。
    radial = height = None
    if abs(math.sin(a)) > 1e-6 and (goal[2]-z)/math.sin(a) > 0:
        run = (goal[2]-z)*math.cos(a)/math.sin(a)
        radial = round(math.hypot(x+run*c, y+run*s)-math.hypot(*goal[:2]), 2)
    if abs(math.cos(a)) > 1e-6 and ahead/math.cos(a) > 0:
        height = round(z + ahead*math.tan(a) - goal[2], 2)
    return dict(pose=tuple(round(v, 2) for v in tip), spot_error_cm=radial,
                height_error_cm=height, commanded_joints=soft.as_list(), measured_joints=real.as_list())


def _arc_step(start, goal):
    """沿底座周围的小步跟进。直线插值会把横向移动的中间目标拉到灯罩下方。"""
    r0, r1 = math.hypot(*start[:2]), math.hypot(*goal[:2])
    a0, a1 = math.atan2(start[1], start[0]), math.atan2(goal[1], goal[0])
    da = math.remainder(a1-a0, math.tau)
    dz = goal[2]-start[2]
    length_bound = math.hypot(r1-r0, max(r0, r1)*da, dz)
    if length_bound <= _MAX_TARGET_STEP_CM:
        return goal
    t = _MAX_TARGET_STEP_CM / length_bound
    r = r0 + (r1-r0)*t
    angle = a0 + da*t
    return r*math.cos(angle), r*math.sin(angle), start[2]+dz*t


def focus_level(item, distance, previous=None):
    """以物品长边/照射距离估计光束开角，分档边界留回差。"""
    size = item.get("size_cm")
    if not size:
        if item["name"] in ("鼠标", "笔", "铅笔", "耳机", "mouse", "pen"):
            return 800
        if item["name"] in ("键盘", "笔记本", "显示器", "屏幕", "书", "keyboard", "laptop", "book"):
            return 0
        return 400
    ratio = size / max(distance, 8)
    narrow = .70 + (.08 if previous == 800 else -.08 if previous == 400 else 0)
    wide = 1.25 + (-.12 if previous == 0 else .12 if previous == 400 else 0)
    return 800 if ratio < narrow else 0 if ratio > wide else 400


@dataclass
class Target:
    uid: str
    name: str
    xyz: tuple
    pose: tuple
    unique: bool
    auto: bool = True
    focus: int | None = None
    state: str = "跟踪中"
    next_check: float = 0
    focus_after: float = 0
    candidate: str = ""
    candidate_position: tuple | None = None
    confirmations: int = 0
    last_stamp: float = 0
    recovering: bool = False
    last_observation: tuple | None = None
    observed_xyz: tuple | None = None
    feedback: dict | None = None
    feedback_after: float = 0
    radial_cm: int = 0
    stable: bool = False
    recovery_trail: tuple = ()
    # xyz 保存本步位置，含桌面修正。observed_xyz 保留观测，offset 是独立的语音微调。
    offset: tuple = (0.0, 0.0)
    revision: int = 0

    def goal(self, xyz):
        return xyz[0]+self.offset[0], xyz[1]+self.offset[1], xyz[2]

    def desired_point(self, xyz, geometry):
        p = item_point(self.name, xyz, geometry)
        return _radial_shift(p, self.radial_cm) if desk_item(self.name, xyz, geometry) else p

    def await_feedback(self):
        self.feedback = None
        self.feedback_after = time.monotonic() + _FEEDBACK_DELAY_S

    def pause_observation(self):
        self.recovering = True
        self.recovery_trail = ()

    def accept_observation(self, xyz, moving):
        previous = self.last_observation or self.xyz
        if not self.recovering and math.dist(previous, xyz) > _OBSERVATION_JUMP_CM:
            self.pause_observation()
        if self.recovering:
            self.recovery_trail = (*self.recovery_trail[-2:], (self.last_stamp, xyz))
            if len(self.recovery_trail) < _RECOVERY_FRAMES:
                return False
            # 同一 ID 的移动物品不必先停下。换 ID 的重关联仍需三帧稳定位置。
            near = all(math.dist(self.recovery_trail[0][1], p) <= _RECOVERY_TOLERANCE_CM
                       for _, p in self.recovery_trail[1:])
            if not near and not (moving and coherent_motion(self.recovery_trail)):
                return False
            self.recovering = False
            self.recovery_trail = ()
        self.last_observation = xyz
        return True


class Tracker:
    def __init__(self, rt):
        self.rt = rt
        self.target = None
        self.generation = 0

    def log(self, text, level="info"):
        if self.rt.panel:
            self.rt.panel.hub.log("TRACK", text, level=level)

    def snapshot(self):
        t = self.target
        if not t:
            return {"active": False}
        observed = t.observed_xyz
        try:
            gap = math.dist(t.desired_point(observed, self.rt.geometry), t.xyz) if observed else None
        except NoClearAim:
            gap = None  # 待确认帧可能跳到转轴上，面板仍可停止跟踪。
        return dict(active=True, name=t.name, object_id=t.uid, state=t.state,
                    auto_focus=t.auto, focus=t.focus, offset_cm=list(t.offset),
                    observed_xyz=observed, goal_xyz=t.goal(t.xyz), pose=t.pose,
                    remaining_cm=round(gap, 2) if gap is not None else None,
                    radial_cm=t.radial_cm, radial_ready=gap is not None and self._radial_ready(t),
                    feedback=t.feedback)

    def _radial_ready(self, t):
        observed = t.observed_xyz
        return bool(t.state == "跟踪中" and t.stable and observed and
                    math.hypot(*observed[:2]) > max(0, -t.radial_cm) and
                    desk_item(t.name, observed, self.rt.geometry) and
                    0 <= time.time()-t.last_stamp <= .8 and
                    math.dist(t.desired_point(observed, self.rt.geometry), t.xyz) < 1.2)

    def adjust_radial(self, uid, step):
        """仅在本次跟踪的物品静止时试调。旧页面、断流、目标改变均不执行。"""
        rt, t = self.rt, self.target
        if not t or t.uid != uid or not self._radial_ready(t):
            return False, "请让正在跟踪的手机或书本平放在桌面，等坐标稳定"
        if type(step) is not int or step not in (-1, 0, 1):
            return False, "只支持向内或向外 1 cm、归零"
        revision = t.revision
        value = t.radial_cm + step if step else 0
        if abs(value) > 20:
            return False, "已到微调边界，请检查标定与光源安装"
        if value == t.radial_cm:
            return True, "桌面径向微调已归零"
        def active():
            return (self.target is t and t.uid == uid and t.revision == revision
                    and not rt._stop.is_set())
        link = rt.link
        try:
            with link.motion_sequence(timeout=0, active=active):
                st = link.status()
                if not link.last_ok or not st.pose_known or st.arm != "IDLE" or st.busy or st.action:
                    return False, "请等机械臂静止后再微调"
                starts = link.illumination_start()
                frame = {}
                rows = read_detections(rt.vision_state, frame=frame) or []
                row = next((r for r in rows if r.get("id") == uid and r["name"] == t.name), None)
                if (not active() or not row or not row.get("valid") or row.get("approx")
                        or row.get("status") != "stable" or not row.get("stable")
                        or not 0 <= time.time()-frame.get("ts", 0) <= .8):
                    return False, "目标已变化或视觉失效，未微调"
                observed = tuple(row[k] for k in "xyz")
                if (not desk_item(t.name, observed, rt.geometry) or
                        math.dist(t.desired_point(observed, rt.geometry), t.xyz) >= 1.2):
                    return False, "目标已移动，未微调"
                point = _radial_shift(t.xyz, value - t.radial_cm)
                goal = t.goal(point)
                aim = plan_spot(goal, t.pose, starts=starts, geometry=rt.geometry, bounds=rt.pose_bounds)
                if not active() or not 0 <= time.time()-frame["ts"] <= .8:
                    return False, "微调已取消，未下发"
                link.illuminate(aim, ms=0)
                if not link.last_ok:
                    return False, link.last_error or "主控未确认微调"
                t.radial_cm, t.xyz, t.pose = value, point, aim.pose
                t.revision += 1
                t.await_feedback()
                self.log(f"{t.name} 桌面径向微调累计 {value:+d} cm，视觉坐标 {observed}，"
                         f"照射目标 {goal}，灯头 {aim.pose}")
                return True, f"本次桌面跟踪径向微调 {value:+d} cm"
        except TimeoutError:
            return False, "机械臂忙，请稍后再试"
        except (ValueError, RuntimeError, OSError) as exc:
            return False, str(exc)

    def _record_feedback(self, t, starts):
        if t.feedback_after == 0:
            return
        goal = t.goal(t.xyz)
        t.feedback = _encoder_feedback(self.rt.geometry, t.pose, goal, starts)
        t.feedback_after = 0
        fb = t.feedback
        if fb:
            self.log(f"{t.name} 编码器估算，上一目标 {goal}，指令关节 {fb['commanded_joints']}，"
                     f"实测关节 {fb['measured_joints']}，光源 {fb['pose']}，"
                     f"同高平面径向差 {fb['spot_error_cm']} cm，截面高度差 {fb['height_error_cm']} cm")
        else:
            self.log(f"{t.name} 关节指令与上次跟踪位姿不一致，跳过该次落点估算", "warn")

    def stop(self):
        self.generation += 1
        old, self.target = self.target, None
        if old:
            self.log(f"已结束跟踪 {old.name}")
        return True, "已结束跟踪" if old else "当前没有跟踪任务"

    def nudge(self, args, *, center=False):
        """在已有的 motion_sequence 中执行。只有主控确认后才更新跟踪偏移。"""
        from .panel.state import parse_pose_text
        rt, t = self.rt, self.target
        link = rt.link
        generation = args.get("_generation", self.generation)
        if generation != self.generation or rt._stop.is_set():
            return False, "已取消微调"
        if center and not t:
            return False, "没有正在跟踪的物品"
        if not center:
            direction, cm = args.get("direction"), args.get("distance_cm")
            if (not isinstance(direction,str) or direction not in DIRECTIONS or
                    type(cm) not in (int,float) or not 0.1 <= cm <= 20):
                return False, "方向或距离无效"
            dx, dy, label = DIRECTIONS[direction]
        ready, reason = rt._arm_bus_ready()
        if not ready:
            return False, reason
        state = parse_pose_text(link._cmd("get"))
        if not link.last_ok or not state.get("pose_known") or state.get("state") != "IDLE":
            return False, "未确认灯头姿态，请回读同步后再试"
        pose = rt.geometry.desk_pose(
            tuple(state[k] for k in ("x","y","z","pitch")), base_deg=state.get("joints", {}).get("base"))
        if not all(map(math.isfinite,pose)):
            return False, "未确认灯头姿态，请回读同步后再试"
        # 跟踪时在物品表面平移，不拿暂时播放表情后的朝向覆盖物品坐标。
        origin = t.goal(t.xyz) if t else spot_on_plane(pose, geometry=rt.geometry, measured=True)
        if t:
            # 物品本身可能在可达范围外，从上次实际可达的光斑开始，避免小步反向无效。
            previous = spot_on_plane(t.pose, t.xyz[2], geometry=rt.geometry)
            if previous and math.dist(previous, origin) > .2:
                origin = previous
        fallback = origin is None
        if fallback:
            origin = (pose[0],pose[1],0.0)
        goal = t.xyz if center else (origin[0]+dx*cm, origin[1]+dy*cm, origin[2])
        try:
            opts = dict(geometry=rt.geometry, bounds=rt.pose_bounds,
                        starts=link.illumination_start() if rt.geometry.shade else ())
            if center or fallback:
                aim = plan_spot(goal, pose, **opts)
            else:
                aim = plan_shift(origin, goal, pose, **opts)
        except ValueError as exc:
            return False, str(exc)
        projected = spot_on_plane(aim.pose, goal[2], geometry=rt.geometry)
        if not projected:
            return False, "当前高度没有可用的光斑落点"
        if not center and not fallback:
            progress = (projected[0]-origin[0])*dx + (projected[1]-origin[1])*dy
            if progress <= 0 or aim.miss >= cm:
                return False, "光斑已到可调边界"
        if generation != self.generation or self.target is not t or rt._stop.is_set():
            return False, "已取消微调"
        if rt.geometry.shade:
            link.illuminate(aim, ms=0)
        else:
            link.pose(*aim.pose, ms=0)
        if not link.last_ok:
            return False, link.last_error or "主控未确认光斑微调"
        link.wait_idle()
        if t and self.target is t:
            # 在边界只记下能达到的偏移，以免反向微调要多走好几步。
            applied = projected if aim.miss > .2 else goal
            t.offset = ((0.,0.) if center else
                        tuple(round(applied[i]-t.xyz[i], 2) for i in (0,1)))
            t.pose = aim.pose
            t.await_feedback()
            t.revision += 1
        if center:
            message = "光斑移向跟踪中心"
        elif aim.miss > .2:
            message = f"光斑向{label}预计移动 {math.dist(origin,projected):.1f} 厘米"
        else:
            message = f"光斑向{label}微调 {cm:g} 厘米"
        if fallback:
            message = "原光轴未照向桌面，以灯头正下方为起点，" + message
        if aim.miss > .2:
            message += f"，无法精确照准，预计偏差 {aim.miss:.1f} 厘米"
        self.log(f"{message}，起点 {origin}，目标 {goal}，灯头 {aim.pose}")
        return True, message

    def manual_focus(self):
        t = self.target
        if t:
            t.auto = False
            t.focus = None

    def _focus(self, t, item, level):
        if not t.auto or self.target is not t or level == t.focus:
            return
        # 聚光舵机独立于机械臂运动，限制切档频率。
        t.focus_after = time.monotonic() + 2
        self.rt.link.preset_focus(level, 1600)
        if not self.rt.link.last_ok:
            raise RuntimeError(self.rt.link.last_error or "聚光未确认")
        t.focus = level
        self.log(f"{t.name} 自动聚光 {level}，估计长边 {item.get('size_cm') or '未知'} cm")

    def start(self, item, xyz, pose, auto, generation):
        if self.generation != generation or self.rt._stop.is_set():
            return "跟踪已取消"
        unique = sum(o["name"] == item["name"] for o in self.rt.ctx.state.objects) == 1
        point = item_point(item["name"], xyz, self.rt.geometry)
        t = Target(item["id"], item["name"], point, pose, unique, auto)
        if item.get("status") in ("stable", "moving"):
            t.observed_xyz = xyz
        t.await_feedback()
        self.target = t
        if self.generation != generation:
            if self.target is t:
                self.target = None
            return "跟踪已取消"
        self.log(f"开始跟踪 {t.name} {t.uid}，视觉坐标 {xyz}，初始目标 {point}，光源指令 {pose}")
        if auto:
            try:
                self._focus(t, item, focus_level(item, math.dist(xyz, pose[:3])))
            except Exception as exc:
                self.log(f"聚光失败 {exc}", "warn")
                return "已开启跟踪，聚光未确认"
        return "已开启跟踪" + (f"，自动聚光 {t.focus}" if t.auto else "")

    def _find(self, t, rows):
        same = [r for r in rows if r["name"] == t.name]
        if len(same) > 1:
            t.unique = False
        match = next((r for r in same if r.get("id") == t.uid), None)
        if match:
            t.confirmations = 0
            return match
        # 本轮记忆 ID 已过期时，仅允许无歧义、同一标定、在原位置附近的目标重关联。
        prefix, sep, _ = t.uid.partition("-")
        if not (sep and t.unique and len(same) == 1 and same[0].get("status") == "stable"
                and same[0].get("valid") and not same[0].get("approx")
                and same[0].get("id", "").startswith(prefix+"-")
                and math.dist(t.last_observation or t.xyz, tuple(same[0][k] for k in "xyz")) <= 12):
            t.confirmations = 0
            return None
        item = same[0]
        uid = item["id"]
        xyz = tuple(item[key] for key in "xyz")
        if (uid == t.candidate and t.candidate_position is not None
                and math.dist(xyz, t.candidate_position) <= _RECOVERY_TOLERANCE_CM):
            t.confirmations += 1
        else:
            t.candidate = uid
            t.candidate_position = xyz
            t.confirmations = 1
        if t.confirmations >= _RECOVERY_FRAMES:
            t.uid = uid
            t.radial_cm = 0
            # 换 ID 已经确认过三帧，不再重复等待；后续仍限制每次跟进距离。
            t.recovering = False
            t.last_observation = xyz
            t.recovery_trail = ()
            return item
        return None

    def tick(self):
        t = self.target
        rt = self.rt
        if not t or rt._stop.is_set() or time.monotonic() < t.next_check:
            return
        t.next_check = time.monotonic() + _TRACK_INTERVAL_S
        try:
            self._update(t)
        except Exception as exc:
            if self.target is t:
                t.state = "暂缓跟踪"
                t.next_check = time.monotonic()+2
                self.log(f"{t.name} 暂缓更新，{exc}", "warn")

    def _set_state(self, t, state):
        previous = t.state
        if state != previous:
            t.state = state
            waiting = "等待机械臂空闲"
            if state != waiting and (state != "跟踪中" or previous != waiting):
                self.log(f"{t.name} · {state}")

    def _observe(self, t, *, previous=None):
        """回读舵机后可再取一次最新帧，同一时间戳不重复计入防抖。"""
        rt = self.rt
        frame = {}
        rows = read_detections(rt.vision_state, frame=frame)
        stamp = frame.get("ts", 0)
        if rows is None or not 0 <= time.time()-stamp <= .8:
            t.observed_xyz = None
            self._set_state(t, "等待视觉恢复")
            t.confirmations = 0
            t.pause_observation()
            return
        if stamp == t.last_stamp:
            return previous
        if stamp < t.last_stamp:
            t.observed_xyz = None
            t.pause_observation()
            self._set_state(t, "等待视觉恢复")
            return
        t.last_stamp = stamp
        t.observed_xyz = None
        item = self._find(t, rows)
        if not item or item.get("approx") or item.get("status") not in ("stable", "moving"):
            self._set_state(t, "等待目标重现")
            t.pause_observation()
            return
        xyz = (tuple(item[k] for k in "xyz") if item.get("valid") and item.get("stable")
               else item.get("motion_xyz"))
        if not xyz:
            self._set_state(t, "等待位置稳定")
            t.pause_observation()
            return
        t.observed_xyz = xyz
        t.stable = item.get("status") == "stable"
        if not t.accept_observation(xyz, item.get("status") == "moving"):
            self._set_state(t, "确认目标位置")
            return
        if t.radial_cm and not desk_item(t.name, xyz, rt.geometry):
            t.radial_cm = 0
            self.log(f"{t.name} 已离开桌面高度范围，清除本次径向微调")
        try:
            return item, t.desired_point(xyz, rt.geometry)
        except NoClearAim as exc:
            self._set_state(t, str(exc))
            return None

    def _update(self, t):
        rt = self.rt
        revision = t.revision
        observation = self._observe(t)
        if not observation:
            return
        item, xyz = observation
        gap = math.dist(t.xyz, xyz)
        move = gap >= 1.2
        focus_due = t.auto and time.monotonic() >= t.focus_after
        feedback_due = rt.geometry.shade and 0 < t.feedback_after <= time.monotonic()
        if not move and not feedback_due and (not focus_due or
                focus_level(item, math.dist(t.goal(xyz), t.pose[:3]), t.focus) == t.focus):
            self._set_state(t, "跟踪中")
            return
        link = rt.link
        active = lambda: self.target is t and t.revision == revision and not rt._stop.is_set()
        # 前台动作优先，丢弃繁忙期间积压的帧。每次只发送一个最新目标。
        try:
            with link.motion_sequence(timeout=0, active=active):
                if not active():
                    return
                st = link.status()
                if not link.last_ok or not st.pose_known:
                    raise RuntimeError("主控未确认当前姿态")
                if st.arm != "IDLE" or st.busy or st.action:
                    self._set_state(t, "等待机械臂空闲")
                    return
                if not active():
                    return
                starts = ()
                if rt.geometry.shade and (move or feedback_due):
                    starts = link.illumination_start()
                    if not active():
                        return
                    # 移动时复用下一步的防撞回读，停下后只额外读一次。
                    self._record_feedback(t, starts)
                if move or starts:
                    latest = self._observe(t, previous=observation)
                    if not latest or not active():
                        return
                    item, xyz = latest
                    gap = math.dist(t.xyz, xyz)
                    move = gap >= 1.2
                observed_xyz = t.observed_xyz
                observed_goal = t.goal(xyz)
                if gap > _MAX_TARGET_STEP_CM:
                    if rt.geometry.shade:
                        step = _arc_step(t.goal(t.xyz), observed_goal)
                        xyz = (step[0]-t.offset[0], step[1]-t.offset[1], step[2])
                    else:
                        ratio = _MAX_TARGET_STEP_CM / gap
                        xyz = tuple(a + (b - a) * ratio for a, b in zip(t.xyz, xyz))
                goal = t.goal(xyz)
                pose = t.pose
                if move:
                    opts = dict(geometry=rt.geometry, bounds=rt.pose_bounds)
                    if rt.geometry.shade:
                        # 不能只围绕上一帧找解。每次都允许抬高，同时检查从当前关节出发的路径。
                        try:
                            if gap > _MAX_TARGET_STEP_CM:
                                # 先确认实际目标可达，避免目标已进入禁区时仍向它移动。
                                plan_pose(*observed_goal, -40, **opts)
                            if any(t.offset):
                                aim = plan_spot(goal, t.pose, starts=starts, **opts)
                            else:
                                aim = plan_pose(*goal, -40, starts=starts, current=t.pose, **opts)
                        except NoClearAim as exc:
                            if t.state != str(exc):
                                self.log(f"{t.name} 无解，观测 {observed_xyz}，本步候选 {goal}，"
                                         f"保持上次目标 {t.goal(t.xyz)}，光源指令 {t.pose}", "warn")
                            self._set_state(t, str(exc))
                            return
                    elif any(t.offset):
                        aim = plan_spot(goal, t.pose, **opts)
                    else:
                        nearby = plan_spot(goal, t.pose, local_only=True, **opts)
                        aim = (nearby if nearby is not None and nearby.miss <= .2
                               else plan_pose(*goal, -40, **opts))
                    pose = aim.pose
                    if not active() or not 0 <= time.time()-t.last_stamp <= .8:
                        return
                    if pose != t.pose:
                        if rt.geometry.shade:
                            link.illuminate(aim, ms=0)
                        else:
                            link.pose(*pose, ms=0)
                        if not link.last_ok:
                            raise RuntimeError(link.last_error or "跟踪位姿未确认")
                        extra = "，使用备用高度" if aim.height_fallback else ""
                        self.log(f"{t.name} 视觉坐标 {observed_xyz}，照射目标 {goal}，"
                                 f"灯头 {pose}，模型预计偏差 {aim.miss:.1f} cm，"
                                 f"剩余 {math.dist(observed_goal, goal):.1f} cm，"
                                 f"状态发布至确认 {(time.time()-t.last_stamp)*1000:.0f} ms{extra}")
                    t.await_feedback()
                    t.xyz, t.pose = xyz, pose
                self._set_state(t, "跟踪中")
                if focus_due and active():
                    level = focus_level(item, math.dist(goal, pose[:3]), t.focus)
                    self._focus(t, item, level)
        except TimeoutError:
            self._set_state(t, "等待机械臂空闲")
