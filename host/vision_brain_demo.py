"""视觉 JSON → 云端大模型 → 灯的动作 → 回传 PC 显示（测试期不发给 ESP）。

链路：
    vision/demo.py --state runs/state.json     # 每秒原子覆盖一帧视觉 JSON
        ↓  本脚本读这份 JSON，压成一句中文（vision/scene.describe_scene）
    百炼 qwen-plus（function calling，工具表见 brain/brain.py）
        ↓  返回 Plan(calls=[ToolCall...]) ——「灯要做什么」
    打印到终端 + 原子写 runs/action.json（以后面板/行为层直接读这份）

没有 key、断网或模型没给出动作时，用 vision/scene.fallback_action 的规则兜底，
所以整条链路在没有云端的机器上也能演示。

用法：
    python -m lamp_host.vision.demo --state runs/state.json        # 终端 A
    python vision_brain_demo.py --state runs/state.json --interval 5   # 终端 B
    python vision_brain_demo.py --once --no-cloud                  # 只看本地兜底
"""
from __future__ import annotations

import argparse
import json
import time
from pathlib import Path
from typing import Any

from lamp_host.brain.brain import Plan
from lamp_host.brain.llm import BrainUnavailable, DashScopeBrain
from lamp_host.config import settings
from lamp_host.vision.scene import describe_scene, fallback_action
from lamp_host.vision.statefile import write_state

# host/ 目录：不管从仓库根还是 host/ 启动，state/action 默认都落在 host/runs/
HOST_DIR = Path(__file__).resolve().parent

SYSTEM = (
    "你是桌上一盏机械臂台灯，能看到摄像头画面里的桌面情况。"
    "根据桌面情况决定灯此刻该做什么：一次最多两个工具调用；"
    "没有明确该做的事就什么都不调。不要调 vision.*、memory.*。"
)


class _Ctx:
    """只给 DashScopeBrain.handle 用的最小上下文（它只读 ctx.history）。"""

    def __init__(self, scene: str) -> None:
        self.history = [
            {"role": "system", "content": SYSTEM},
            {"role": "user", "content": f"当前桌面：{scene}。你现在要做什么？"},
        ]


def load_state(path: Path) -> dict:
    return json.loads(path.read_text(encoding="utf-8"))


def fmt_calls(plan: Plan) -> str:
    if not plan.calls:
        return "（不动作）"
    return "；".join(f"{c.name}({json.dumps(c.args, ensure_ascii=False)})"
                     for c in plan.calls)


def decide(payload: dict, brain: DashScopeBrain | None) -> dict:
    """一次决策：能用云端就用云端，否则本地兜底。返回落盘用的 dict。"""
    scene = describe_scene(payload)
    out: dict[str, Any] = {"ts": round(time.time(), 3), "scene": scene,
                           "calls": [], "reply": "", "error": None}
    if brain is not None:
        started = time.monotonic()
        prompt = f"当前桌面：{scene}。你现在要做什么？"
        try:
            plan = brain.handle(prompt, _Ctx(scene))
            out["source"] = "cloud"
            out["cost_s"] = round(time.monotonic() - started, 2)
            out["calls"] = [{"tool": c.name, "args": c.args} for c in plan.calls]
            out["reply"] = plan.reply
            if plan.calls:
                return out
            out["error"] = "大模型没有给出动作，改用本地规则"
        except BrainUnavailable as exc:
            out["source"] = "fallback"
            out["error"] = str(exc)
    else:
        out["source"] = "fallback"

    act = fallback_action(payload)
    out["source"] = "fallback"
    out["calls"] = [{"tool": act["tool"], "args": act["args"]}]
    out["reply"] = act["why"]
    return out


def show(decision: dict, out_path: Path | None) -> None:
    tag = "云端" if decision["source"] == "cloud" else "本地兜底"
    print(f"[scene] {decision['scene']}")
    calls = "；".join(f"{c['tool']}({json.dumps(c['args'], ensure_ascii=False)})"
                      for c in decision["calls"]) or "（不动作）"
    print(f"[决策/{tag}] {calls}    ← {decision['reply']}")
    if decision.get("error"):
        print(f"[提示] {decision['error']}")
    print(f"[PC] 测试期只回传 PC：{calls} 已显示，不发给 ESP")
    if out_path is not None:
        write_state(out_path, decision, indent=2)
        print(f"[file] 已写 {out_path}")


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description="视觉 JSON → 云端大模型 → 动作显示")
    ap.add_argument("--state", type=Path, default=HOST_DIR / "runs/state.json",
                    help="vision demo --state 落下的视觉 JSON")
    ap.add_argument("--out", type=Path, default=HOST_DIR / "runs/action.json",
                    help="把决策原子写成这个 JSON（面板/行为层以后读它）")
    ap.add_argument("--interval", type=float, default=5.0,
                    help="轮询间隔秒；模型 1~3s 才回，比这更快没意义")
    ap.add_argument("--once", action="store_true", help="按一次就退出")
    ap.add_argument("--no-cloud", action="store_true", help="跳过云端，只演示本地兜底")
    ap.add_argument("--cfg", default=None, help="settings.yaml 路径")
    a = ap.parse_args(argv)

    cfg = settings.load(a.cfg)
    bcfg = dict(settings.get(cfg, "brain", {}) or {})
    brain = None if a.no_cloud else DashScopeBrain(bcfg)

    last_scene = ""
    while True:
        try:
            payload = load_state(a.state)
        except (OSError, json.JSONDecodeError) as exc:
            print(f"[等待] 读不到 {a.state}：{exc}（先跑 vision demo --state ...）")
            if a.once:
                return 1
            time.sleep(a.interval)
            continue

        scene = describe_scene(payload)
        if scene == last_scene and not a.once:
            time.sleep(a.interval)
            continue
        last_scene = scene
        decision = decide(payload, brain)
        show(decision, a.out)
        if a.once:
            return 0
        time.sleep(a.interval)


if __name__ == "__main__":
    raise SystemExit(main())
