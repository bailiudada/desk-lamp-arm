"""每轮联调只锁定一个物品，使用本地视觉帧更新光轴。"""
from dataclasses import dataclass
import math
import time

from .aim import plan_pose, plan_spot, plan_shift, spot_on_plane
from .world import to_desk_z
from .vision.memory import EXCLUDED
from .vision.statefile import read_detections

DIRECTIONS = {"left": (0, 1, "左"), "right": (0, -1, "右"),
              "forward": (1, 0, "前"), "backward": (-1, 0, "后")}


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
    confirmations: int = 0
    last_stamp: float = 0
    # 保留原始物品坐标用于移动判定和重新识别。偏移只叠加到照射目标。
    offset: tuple = (0.0, 0.0)
    revision: int = 0

    def goal(self, xyz):
        return xyz[0]+self.offset[0], xyz[1]+self.offset[1], xyz[2]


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
        return dict(active=True, name=t.name, object_id=t.uid, state=t.state,
                    auto_focus=t.auto, focus=t.focus, offset_cm=list(t.offset))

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
        pose = (state["x"], state["y"], to_desk_z(state["z"], rt.desk_h), state["pitch"])
        if not all(map(math.isfinite,pose)):
            return False, "未确认灯头姿态，请回读同步后再试"
        # 跟踪时在物品表面平移，不拿暂时播放表情后的朝向覆盖物品坐标。
        origin = t.goal(t.xyz) if t else spot_on_plane(pose)
        if t:
            # 物品本身可能在可达范围外，从上次实际可达的光斑开始，避免小步反向无效。
            previous = spot_on_plane(t.pose, t.xyz[2])
            if previous and math.dist(previous, origin) > .2:
                origin = previous
        fallback = origin is None
        if fallback:
            origin = (pose[0],pose[1],0.0)
        goal = t.xyz if center else (origin[0]+dx*cm, origin[1]+dy*cm, origin[2])
        if center or fallback:
            aim = plan_spot(goal, pose, height=rt.desk_h, bounds=rt.pose_bounds)
        else:
            aim = plan_shift(origin, goal, pose, height=rt.desk_h, bounds=rt.pose_bounds)
        projected = spot_on_plane(aim.pose, goal[2])
        if not projected:
            return False, "当前高度没有可用的光斑落点"
        if not center and not fallback:
            progress = (projected[0]-origin[0])*dx + (projected[1]-origin[1])*dy
            if progress <= 0 or aim.miss >= cm:
                return False, "光斑已到可调边界"
        if generation != self.generation or self.target is not t or rt._stop.is_set():
            return False, "已取消微调"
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
        t = Target(item["id"], item["name"], xyz, pose, unique, auto)
        self.target = t
        if self.generation != generation:
            if self.target is t:
                self.target = None
            return "跟踪已取消"
        self.log(f"开始跟踪 {t.name} {t.uid}")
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
                and math.dist(t.xyz, tuple(same[0][k] for k in "xyz")) <= 12):
            t.confirmations = 0
            return None
        uid = same[0]["id"]
        t.confirmations = t.confirmations+1 if uid == t.candidate else 1
        t.candidate = uid
        if t.confirmations >= 3:
            t.uid = uid
            return same[0]
        return None

    def tick(self):
        t = self.target
        rt = self.rt
        if not t or rt._stop.is_set() or time.monotonic() < t.next_check:
            return
        t.next_check = time.monotonic() + .2
        try:
            self._update(t)
        except Exception as exc:
            if self.target is t:
                t.state = "暂缓跟踪"
                t.next_check = time.monotonic()+2
                self.log(f"{t.name} 暂缓更新，{exc}", "warn")

    def _update(self, t):
        rt = self.rt
        frame = {}
        rows = read_detections(rt.vision_state, frame=frame)
        stamp = frame.get("ts", 0)
        if rows is None or not 0 <= time.time()-stamp <= .8:
            t.state = "等待视觉恢复"
            t.confirmations = 0
            return
        if stamp <= t.last_stamp:
            return
        t.last_stamp = stamp
        item = self._find(t, rows)
        if not item or item.get("approx") or item.get("status") not in ("stable", "moving"):
            t.state = "等待目标重现"
            return
        xyz = (tuple(item[k] for k in "xyz") if item.get("valid") and item.get("stable")
               else item.get("motion_xyz"))
        if not xyz:
            t.state = "等待位置稳定"
            return
        t.state = "跟踪中"
        move = math.dist(t.xyz, xyz) >= 1.5
        revision = t.revision
        goal = t.goal(xyz)
        pose = t.pose
        if move:
            if any(t.offset):
                pose = plan_spot(goal, t.pose, height=rt.desk_h, bounds=rt.pose_bounds).pose
            else:
                pose = plan_pose(*xyz, -40, height=rt.desk_h, bounds=rt.pose_bounds).pose
        level = focus_level(item, math.dist(goal, pose[:3]), t.focus)
        focus = t.auto and level != t.focus and time.monotonic() >= t.focus_after
        if not move and not focus:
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
                    t.state = "等待机械臂空闲"
                    return
                if not active() or time.time()-stamp > .8:
                    return
                if move:
                    if pose != t.pose:
                        link.pose(*pose, ms=0)  # 固件按关节速度和加速度规划
                        if not link.last_ok:
                            raise RuntimeError(link.last_error or "跟踪位姿未确认")
                        self.log(f"{t.name} 目标 {xyz}，光斑 {goal}，灯头 {pose}")
                    t.xyz, t.pose = xyz, pose
                if focus and active():
                    self._focus(t, item, level)
        except TimeoutError:
            t.state = "等待机械臂空闲"
