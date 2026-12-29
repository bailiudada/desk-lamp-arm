"""预设动作（落点序列）的校验、存取与真机播放。

一个预设就是一份 JSON，落在 ``host/presets/<name>.json``：

```json
{
  "version": 1,
  "name": "wave_demo",
  "label": "挥手演示",
  "loop": false,
  "steps": [
    {"x": 20.0, "y": -8.0, "z": 16.0, "pitch": -30.0,
     "move_ms": 800, "hold_ms": 300}
  ]
}
```

坐标是桌面系 D（cm / 度）：x 前 / y 左 / z 上，z=0 是桌面。
``move_ms`` 是相邻两个落点之间的运动时长，``hold_ms`` 是到位后的停留时长。
和固件 ``ActionLibrary`` 的关键帧语义一致，但这里用桌面坐标表达、由上位机按
``pose`` 逐点下发，改完不用重新烧固件。
"""
from __future__ import annotations

import json
import math
import os
import re
import threading
import time
from pathlib import Path
from typing import Any

from lamp_host.link.focus import FOCUS_MAX, valid_focus_position
from lamp_host.link.light import check_preset_brightness, valid_light
from .bridge import configured_geometry, pose_bounds
from .kinematics import WorldPose, inverse

VERSION = 1
MAX_STEPS = 64
MOVE_MS_RANGE = (200, 5000)      # 与 bridge.move_to 的夹取范围一致
HOLD_MS_RANGE = (0, 10000)
_NAME_RE = re.compile(r"^[A-Za-z0-9_\-\u4e00-\u9fff]{1,24}$")


def preset_dir() -> Path:
    """预设库目录：默认 ``host/presets``；测试可用环境变量 LAMP_PRESET_DIR 隔离。"""
    env = os.environ.get("LAMP_PRESET_DIR", "").strip()
    if env:
        return Path(env)
    return Path(__file__).resolve().parents[2] / "presets"


def _num(value: Any, field: str, index: int) -> float:
    try:
        v = float(value)
    except (TypeError, ValueError) as exc:
        raise ValueError(f"第 {index + 1} 个落点的 {field} 不是数字") from exc
    if not math.isfinite(v):
        raise ValueError(f"第 {index + 1} 个落点的 {field} 必须是有限数字")
    return v


def _preset_bounds(geometry, bounds):
    """面板传入实际配置的限位。仅独立工具在未指定机型时读取启动环境。"""
    if geometry is None:
        return bounds if bounds is not None else pose_bounds()
    from lamp_host.aim import pose_ranges
    return pose_ranges(bounds or {}, geometry)


def validate_preset(data: Any, *, check_reach: bool = False, adjust: bool = False,
                    geometry=None, bounds=None) -> dict[str, Any]:
    """校验并规范化预设；非法时抛 ``ValueError``（消息可直接给页面看）。"""
    if not isinstance(data, dict):
        raise ValueError("预设必须是 JSON 对象")
    name = str(data.get("name", "")).strip()
    if not _NAME_RE.match(name):
        raise ValueError("预设名称只能是 1-24 位中文/字母/数字/下划线/连字符，不含空格或路径符号")
    label = str(data.get("label") or name).strip()[:40]
    raw_steps = data.get("steps")
    if not isinstance(raw_steps, (list, tuple)) or not raw_steps:
        raise ValueError("预设至少需要 1 个落点")
    if len(raw_steps) > MAX_STEPS:
        raise ValueError(f"预设最多 {MAX_STEPS} 个落点")

    bounds = _preset_bounds(geometry, bounds)
    if adjust or check_reach:
        geometry = geometry or configured_geometry()
    steps: list[dict[str, Any]] = []
    for i, raw in enumerate(raw_steps):
        if not isinstance(raw, dict):
            raise ValueError(f"第 {i + 1} 个落点必须是对象")
        step: dict[str, Any] = {}
        for axis in ("x", "y", "z", "pitch"):
            if axis not in raw:
                raise ValueError(f"第 {i + 1} 个落点缺少 {axis}")
            v = _num(raw[axis], axis, i)
            lo, hi = bounds[axis]
            if not adjust and not (lo <= v <= hi):
                raise ValueError(
                    f"第 {i + 1} 个落点的 {axis}={v:g} 超出安全范围 [{lo:g}, {hi:g}]")
            step[axis] = round(v, 2)
        if adjust:
            from lamp_host.aim import plan_pose
            axes = ("x","y","z","pitch")
            target = plan_pose(*(step[k] for k in axes), bounds=bounds,
                               geometry=geometry, illuminate=False)
            step.update(zip(axes, target.pose))
        move_ms = _num(raw.get("move_ms", 800), "move_ms", i)
        hold_ms = _num(raw.get("hold_ms", 300), "hold_ms", i)
        if not (MOVE_MS_RANGE[0] <= move_ms <= MOVE_MS_RANGE[1]):
            raise ValueError(
                f"第 {i + 1} 个落点的 move_ms 需在 {MOVE_MS_RANGE[0]}~{MOVE_MS_RANGE[1]} ms")
        if not (HOLD_MS_RANGE[0] <= hold_ms <= HOLD_MS_RANGE[1]):
            raise ValueError(
                f"第 {i + 1} 个落点的 hold_ms 需在 {HOLD_MS_RANGE[0]}~{HOLD_MS_RANGE[1]} ms")
        step["move_ms"] = int(round(move_ms))
        step["hold_ms"] = int(round(hold_ms))
        if "focus" in raw:
            if not valid_focus_position(raw["focus"]):
                raise ValueError(f"第 {i + 1} 个落点的聚光值必须是 0–{FOCUS_MAX} 的整数")
            step["focus"] = raw["focus"]
        if raw.get("light") is not None:
            light = raw["light"]
            if (not isinstance(light, dict) or set(light) != {"brightness","cct"}
                    or not valid_light(**light)):
                raise ValueError("亮度应为 0–200、色温应为 0–100，均为整数")
            step["light"] = dict(light)
        steps.append(step)

    preset: dict[str, Any] = {
        "version": VERSION,
        "name": name,
        "label": label,
        "loop": bool(data.get("loop", False)),
        "steps": steps,
    }
    if data.get("version",1) not in (1,2):
        raise ValueError("不支持的预设版本")
    if "metadata" in data or data.get("version")==2 or any("light" in s or "focus" in s for s in steps):
        meta = data.get("metadata",{})
        if not isinstance(meta,dict):
            raise ValueError("metadata 必须是对象")
        preset["version"] = 2
        preset["metadata"] = {"description": str(meta.get("description", label))[:160]}
        for k in ("enabled","allow_autonomous","restore_pose","restore_light"):
            v = meta.get(k, k=="enabled")
            if type(v) is not bool:
                raise ValueError(f"{k} 必须是布尔值")
            preset["metadata"][k] = v
    if check_reach:
        guard = geometry.shade
        joints = []
        for i, step in enumerate(steps):
            wire = geometry.wire_pose(tuple(step[k] for k in ("x","y","z","pitch")))
            if geometry.eccentric:
                for axis, value in zip(("x", "y", "z", "pitch"), geometry.desk_pose(wire)):
                    lo, hi = bounds[axis]
                    if not lo <= round(value, 1) <= hi:
                        raise ValueError(f"第 {i + 1} 个落点的 {axis} 换算后超出安全范围")
            r = inverse(WorldPose(*wire))
            if not r.ok:
                raise ValueError(f"第 {i + 1} 个落点逆解失败（{r.status}）")
            if guard and not guard.destination_clear(r.joints, geometry):
                raise ValueError(f"第 {i + 1} 个落点的灯罩间隙不足")
            joints.append(r.joints)
        if guard:
            # 整组提前检查，防止播放到一半才发现旧预设会碰到新底座。
            if preset["loop"]:
                joints.append(joints[0])
            for i, (a, b) in enumerate(zip(joints, joints[1:])):
                if not guard.safe_path(a, b, geometry):
                    raise ValueError(f"第 {i+1} 个落点到下一落点的灯罩路径间隙不足")
    return preset


def _path_for(name: str) -> Path:
    return preset_dir() / f"{name}.json"


def list_presets(*, include_requested=False, geometry=None, bounds=None) -> list[dict[str, Any]]:
    """读出预设库（按名称排序）；坏文件跳过，不让一个坏文件拖垮整个面板。"""
    directory = preset_dir()
    if not directory.is_dir():
        return []
    out: list[dict[str, Any]] = []
    for path in sorted(directory.glob("*.json")):
        try:
            raw = json.loads(path.read_text(encoding="utf-8"))
            preset = validate_preset(raw, adjust=True, geometry=geometry, bounds=bounds)
            if include_requested:
                preset["_requested"] = [tuple(float(s[k]) for k in ("x", "y", "z", "pitch"))
                                        for s in raw["steps"]]
            out.append(preset)
        except Exception:
            continue
    return out


def save_preset(data: Any, *, bounds=None) -> dict[str, Any]:
    """校验后写入 ``presets/<name>.json``（同名覆盖）。"""
    preset = validate_preset(data, bounds=bounds)
    directory = preset_dir()
    directory.mkdir(parents=True, exist_ok=True)
    _path_for(preset["name"]).write_text(
        json.dumps(preset, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    return preset


def load_preset(name: str, *, bounds=None) -> dict[str, Any]:
    if not _NAME_RE.match(str(name or "")):
        raise ValueError("非法预设名称")
    path = _path_for(name)
    if not path.is_file():
        raise ValueError(f"预设 {name} 不存在")
    return validate_preset(json.loads(path.read_text(encoding="utf-8")), bounds=bounds)


class PresetPlayer:
    """按落点顺序逐条下发 ``pose``，每条之间按 move_ms/hold_ms 停顿。

    播放跑在后台线程里，不阻塞 WebSocket 对主控指令角的轮询。
    停止时置位事件并给主控发 ``stop``，机械臂会立即停在当前位置。
    """

    def __init__(self, bridge, *, geometry=None, bounds=None):
        self.bridge = bridge
        self.bounds = _preset_bounds(geometry, bounds)
        self.geometry = geometry or configured_geometry()
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self._state: dict[str, Any] = {
            "state": "idle", "name": "", "index": 0, "total": 0, "error": "",
        }

    @property
    def state(self) -> dict[str, Any]:
        with self._lock:
            return dict(self._state)

    @property
    def playing(self) -> bool:
        t = self._thread
        return bool(t is not None and t.is_alive())

    def play(self, data: Any) -> dict[str, Any]:
        preset = validate_preset(data, check_reach=True, adjust=True, geometry=self.geometry,
                                 bounds=self.bounds)
        if not getattr(self.bridge, "connected", False):
            raise ValueError("未连接机械臂设备")
        with self._lock:
            if self.playing:
                raise ValueError("预设正在播放，先停止再播")
            self._stop.clear()
            self._state = {
                "state": "playing", "name": preset["name"],
                "index": 0, "total": len(preset["steps"]), "error": "", "log": [],
            }
            self._thread = threading.Thread(
                target=self._guarded_run, args=(preset, data["steps"]), daemon=True, name="preset-player")
            self._thread.start()
        return preset

    def disconnected(self):
        # Called from the bridge under its I/O lock. Never join or send a stop here.
        with self._lock:
            if self.playing:
                self._stop.set()
                self._state.update(state="error", error="主控断线，预设已中止，请重新播放")

    def stop(self) -> dict[str, Any]:
        self._stop.set()
        try:
            self.bridge.stop()
        except Exception as exc:  # 设备刚断开时停止失败不影响状态复位
            with self._lock:
                self._state["error"] = str(exc)
        t = self._thread
        if t is not None and t.is_alive() and t is not threading.current_thread():
            t.join(timeout=1.5)
        with self._lock:
            if self._state.get("state") == "playing":
                self._state["state"] = "idle"
        return self.state

    def _set_state(self, **kw: Any) -> None:
        with self._lock:
            self._state.update(kw)

    def _log_step(self, index, message):
        with self._lock:
            text = f"{self._state['name']} 落点 {index+1}/{self._state['total']} {message}"
            self._state["log"] = (self._state.get("log", []) + [text])[-300:]
        print(f"[PRESET] {text}", flush=True)

    def _send_step(self, step: dict[str, Any], index: int) -> dict[str, Any] | None:
        """下发一个落点；固件回 BUSY 说明上一条还没走完，稍等重发（停留 0ms 时常见）。"""
        rejected = []
        axes = ("x", "y", "z", "pitch")
        goal = tuple(step[k] for k in axes)
        deadline = time.monotonic() + max(2.5, step["move_ms"] / 1000.0 + 1.5)
        while True:
            if self._stop.is_set():
                return None
            res = self.bridge.move_to(
                step["x"], step["y"], step["z"], step["pitch"], step["move_ms"])
            if not res.get("sent"):
                raise RuntimeError("设备未接收 pose（连接已断开）")
            reply = list(res.get("reply") or [])
            self._log_step(index, f"下发 {tuple(step[k] for k in axes)} 回包 {reply}")
            bad = [ln for ln in reply if ln.startswith("ERR ") or " 失败" in ln
                   or (ln.startswith("pose ") and ln.split()[1:2] not in (["OK"], ["ACCEPTED"]))]
            if not bad:
                if "OK pose" not in reply:
                    raise RuntimeError("未确认落点，已中止播放")
                return res
            if ("ERR pose" in reply and len(rejected) < 2 and
                    any(ln.startswith(("pose OUT_OF_REACH", "pose LIMIT_VIOLATION", "pose TOO_CLOSE"))
                        for ln in reply) and not any("ABORTED" in ln for ln in reply)):
                from lamp_host.aim import plan_pose
                rejected.append(tuple(step[k] for k in axes))
                aim = plan_pose(*goal, geometry=self.geometry, bounds=self.bounds,
                                illuminate=False, excluded=rejected)
                step = dict(step, **dict(zip(axes, aim.pose)))
                continue
            busy = any("BUSY" in ln for ln in reply)
            if busy and time.monotonic() < deadline:
                if self._stop.wait(0.06):
                    return None
                continue
            raise RuntimeError("固件拒绝第 %d 个落点：%s" % (index + 1, bad[0]))

    def _guarded_run(self, preset, requested):
        from contextlib import nullcontext
        sequence = getattr(self.bridge, "playback", None)
        try:
            if hasattr(self.bridge, "link"):
                check_preset_brightness(self.bridge.link, preset["steps"])
            with sequence(self._stop) if sequence else nullcontext():
                self._run(preset, requested)
        except Exception as exc:
            self._stop.set()
            self._set_state(state="error", error=str(exc))

    def _run(self, preset: dict[str, Any], requested) -> None:
        steps = preset["steps"]
        loop = bool(preset.get("loop", False))
        try:
            while not self._stop.is_set():
                for i, step in enumerate(steps):
                    if self._stop.is_set():
                        break
                    self._set_state(index=i)
                    t0 = time.monotonic()
                    self._log_step(i, f"原始目标 {requested[i]} 规划 {step}")
                    if self._send_step(step, i) is None:
                        break
                    if "focus" in step and not self._stop.is_set():
                        self.bridge.preset_focus(step["focus"], step["move_ms"])
                    if step.get("light") and not self._stop.is_set():
                        self.bridge.set_light(**step["light"])
                    elapsed = time.monotonic() - t0
                    total = (step["move_ms"] + step["hold_ms"]) / 1000.0
                    # 旧机型按时长计时并留 30ms 余量。带灯罩的机型需等待主控确认空闲。
                    remaining = max(0.0, total - elapsed) + 0.03
                    if hasattr(self.bridge, "wait_for_step"):
                        self.bridge.wait_for_step(self._stop, remaining, hold_s=step["hold_ms"]/1000)
                    else:
                        self._stop.wait(remaining)
                    if self._stop.is_set():
                        break
                    self._log_step(i, f"已确认下发，耗时 {(time.monotonic()-t0)*1000:.0f}ms")
                if not loop or self._stop.is_set():
                    break
            with self._lock:
                if self._state["state"] != "error":
                    self._state.update(state="idle", index=(len(steps) if not loop else 0))
        except Exception as exc:
            self._log_step(self.state["index"], f"失败 {exc}")
            self._set_state(state="error", error=str(exc))
            # error 也要让界面看到；下一次 play/stop 会覆盖
        finally:
            self._stop.set()


__all__ = [
    "PresetPlayer", "VERSION", "MAX_STEPS", "MOVE_MS_RANGE", "HOLD_MS_RANGE",
    "preset_dir", "validate_preset", "list_presets", "save_preset", "load_preset",
]
