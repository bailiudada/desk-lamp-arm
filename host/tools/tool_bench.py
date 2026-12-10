#!/usr/bin/env python3
"""大模型工具调用基准（S11 工具正确率 / S12 上下文 token 的唯一数据来源）。

为什么要有它
------------
"模型能正确调用工具"这句话没法验收——除非有固定用例、固定判据、可重复跑。
这个脚本就是那把尺子：读一份 YAML 用例表，逐条问模型，比对它实际调了什么，
最后给出「正确率 + 每轮 token」两个数，正好同时交掉 S11 和 S12。

用例表在 ``tools/tool_cases.yaml``，**增删用例只改那个文件，不用动这个脚本**。

用法
----
    cd host
    python tools/tool_bench.py                    # 跑全部
    python tools/tool_bench.py --only A0          # 只跑 A01..A07
    python tools/tool_bench.py --repeat 3         # 每轮跑 3 次看稳定性
    python tools/tool_bench.py --json runs/bench.json
    python tools/tool_bench.py --no-cloud         # 不联网，验证脚本自身能跑

    # 没设环境变量时从 settings.yaml 或本机 DPAPI 取 key，与主程序同一套逻辑
    set DASHSCOPE_API_KEY=sk-xxx

判据
----
工具名对 + ``expect`` 里写出的参数全对 = 这条过。回复文本不参与判定
（同一个意思说法太多，卡文本会把好模型判成错），但会把回复打印出来供人看。

退出码
------
0  正常跑完（正确率高低不影响退出码，除非给了 --min-pass）
1  低于 --min-pass
2  环境问题（没 key、用例表写错）
"""
from __future__ import annotations

import argparse
import json
import statistics
import sys
import time
from pathlib import Path
from typing import Any

HOST_DIR = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(HOST_DIR))

from lamp_host.brain.brain import TOOLS, Plan, StubBrain, ToolCall  # noqa: E402
from lamp_host.brain.context import ContextManager  # noqa: E402
from lamp_host.brain.llm import BrainUnavailable, DashScopeBrain  # noqa: E402
from lamp_host.config import settings  # noqa: E402

DEFAULT_CASES = Path(__file__).resolve().parent / "tool_cases.yaml"


# ---------------------------------------------------------------- 显示宽度
def _w(s: str) -> int:
    """终端显示宽度：中日韩字符占两列，用它才能把表对齐。"""
    return sum(2 if ord(c) > 0x2E80 else 1 for c in str(s))


def _pad(s: str, width: int) -> str:
    s = str(s)
    return s + " " * max(0, width - _w(s))


def _clip(s: str, width: int) -> str:
    s = str(s).replace("\n", " ")
    if _w(s) <= width:
        return s
    out, acc = "", 0
    for c in s:
        acc += 2 if ord(c) > 0x2E80 else 1
        if acc > width - 1:
            break
        out += c
    return out + "…"


# ---------------------------------------------------------------- 用例表
def load_cases(path: Path) -> tuple[list[dict], list[dict]]:
    """读 YAML 并做结构校验。写错了当场报出来，别跑到一半才发现。"""
    try:
        import yaml
    except ImportError:
        raise SystemExit("缺 PyYAML：pip install pyyaml")

    if not path.exists():
        raise SystemExit(f"找不到用例表：{path}")
    data = yaml.safe_load(path.read_text(encoding="utf-8")) or {}
    cases = data.get("cases") or []
    scene = data.get("default_scene") or []
    if not cases:
        raise SystemExit(f"{path} 里没有 cases")

    known = set(TOOLS)
    seen: set[str] = set()
    problems: list[str] = []
    for i, c in enumerate(cases, 1):
        cid = str(c.get("id") or f"#{i}")
        if cid in seen:
            problems.append(f"{cid}: id 重复")
        seen.add(cid)
        if not str(c.get("ask") or "").strip():
            problems.append(f"{cid}: ask 为空")
        plans = c.get("expect")
        if not isinstance(plans, list) or not plans:
            problems.append(f"{cid}: expect 必须是非空列表（不调工具写 [ ]）")
            continue
        for plan in plans:
            if not isinstance(plan, list):
                problems.append(f"{cid}: expect 的每一项必须是「调用列表」，单个方案也要包一层 []")
                continue
            for call in plan:
                tool = (call or {}).get("tool")
                if tool not in known:
                    problems.append(f"{cid}: 未知工具 {tool!r}，可选 {sorted(known)}")
                if call.get("args") is not None and not isinstance(call["args"], dict):
                    problems.append(f"{cid}: {tool} 的 args 必须是字典")
        for tool in c.get("forbid") or []:
            if tool not in known:
                problems.append(f"{cid}: forbid 里有未知工具 {tool!r}")
    if problems:
        raise SystemExit("用例表有问题：\n  - " + "\n  - ".join(problems))
    return cases, scene


# ---------------------------------------------------------------- 匹配
def _args_match(want: dict, got: dict, tol: float = 1e-6) -> bool:
    """子集匹配：只比 want 里出现的键。数字带容差，字符串忽略大小写和空白。"""
    for k, v in (want or {}).items():
        if k not in got:
            return False
        g = got[k]
        if isinstance(v, bool) or isinstance(g, bool):
            if bool(v) != bool(g):
                return False
        elif isinstance(v, (int, float)) and isinstance(g, (int, float)):
            if abs(float(v) - float(g)) > tol:
                return False
        elif str(v).strip().lower() != str(g).strip().lower():
            return False
    return True


def _plan_match(want: list, got: list[ToolCall]) -> bool:
    """按顺序逐个对上；调用数必须一致（多调一个也算错）。"""
    if len(want) != len(got):
        return False
    for w, g in zip(want, got):
        if (w or {}).get("tool") != g.name:
            return False
        if not _args_match((w or {}).get("args") or {}, g.args or {}):
            return False
    return True


def judge(case: dict, plan: Plan) -> tuple[bool, str]:
    """返回 (是否通过, 不通过的原因)。"""
    plans = case.get("expect") or []
    for want in plans:
        if _plan_match(want, plan.calls):
            break
    else:
        want_txt = " 或 ".join(
            "[" + ", ".join(str((c or {}).get("tool")) for c in p) + "]"
            for p in plans)
        got_txt = "[" + ", ".join(c.name for c in plan.calls) + "]" if plan.calls else "[不动作]"
        return False, f"期望 {want_txt}，实际 {got_txt}"

    banned = set(case.get("forbid") or [])
    hit = [c.name for c in plan.calls if c.name in banned]
    if hit:
        return False, f"出现了不该调的工具：{', '.join(hit)}"
    return True, ""


# ---------------------------------------------------------------- 单条执行
def run_case(case: dict, brain: Any, scene: list[dict], cfg: dict) -> dict:
    cid = str(case.get("id") or "?")
    ask = str(case.get("ask") or "")
    out: dict[str, Any] = {"id": cid, "ask": ask, "ok": False, "why": "",
                           "calls": [], "reply": "", "tokens": None,
                           "elapsed_s": None, "note": case.get("note", "")}

    # 每条用例一个全新上下文：避免上一条的对话污染这一条，
    # 也保证 token 统计是「单轮冷启动」的真实值，而不是越聊越大。
    cm = ContextManager(
        persona=(cfg.get("persona") or "").strip() or ContextManager().persona,
        max_turns=int(cfg.get("max_turns", 6)),
        max_chars=int(cfg.get("max_chars", 6000)),
    )
    if case.get("vision", True):
        cm.set_objects(case.get("scene") or scene)
    for k, v in (case.get("memory") or {}).items():
        cm.remember(str(k), str(v))

    started = time.monotonic()
    try:
        plan = brain.handle(ask, cm.snapshot(ask))
    except BrainUnavailable as exc:
        out["why"] = f"调用失败：{exc}"
        out["elapsed_s"] = round(time.monotonic() - started, 2)
        return out
    except Exception as exc:                     # 解析异常等，也要记下来别中断整批
        out["why"] = f"{type(exc).__name__}: {exc}"
        out["elapsed_s"] = round(time.monotonic() - started, 2)
        return out

    out["elapsed_s"] = round(time.monotonic() - started, 2)
    out["calls"] = [{"tool": c.name, "args": c.args} for c in plan.calls]
    out["reply"] = plan.reply
    usage = getattr(brain, "last_usage", None) or {}
    if usage:
        out["tokens"] = {"prompt": usage.get("prompt_tokens"),
                         "completion": usage.get("completion_tokens"),
                         "total": usage.get("total_tokens")}
    ok, why = judge(case, plan)
    out["ok"], out["why"] = ok, why
    return out


# ---------------------------------------------------------------- 汇总
def _pct(vals: list[int], q: float) -> int:
    if not vals:
        return 0
    vals = sorted(vals)
    idx = min(len(vals) - 1, max(0, int(round(q * (len(vals) - 1)))))
    return vals[idx]


def summarize(results: list[dict]) -> dict:
    total = len(results)
    passed = sum(1 for r in results if r["ok"])
    toks = [r["tokens"]["total"] for r in results
            if r.get("tokens") and isinstance(r["tokens"].get("total"), int)]
    times = [r["elapsed_s"] for r in results if r.get("elapsed_s") is not None]
    return {
        "total": total,
        "passed": passed,
        "rate": round(passed / total, 3) if total else 0.0,
        "tokens_avg": round(statistics.fmean(toks), 1) if toks else None,
        "tokens_max": max(toks) if toks else None,
        "tokens_p95": _pct(toks, 0.95) if toks else None,
        "tokens_samples": len(toks),
        "elapsed_avg_s": round(statistics.fmean(times), 2) if times else None,
        "elapsed_max_s": max(times) if times else None,
    }


def report(results: list[dict], summary: dict, show_all: bool) -> None:
    print()
    print(f"{_pad('编号', 6)}{_pad('用户原话', 26)}{_pad('实际调用', 34)}{_pad('耗时', 7)}token  结果")
    print("-" * 100)
    for r in results:
        if not show_all and r["ok"]:
            continue
        calls = "; ".join(
            "%s(%s)" % (c["tool"], ", ".join(f"{k}={v}" for k, v in (c["args"] or {}).items()))
            for c in r["calls"]) or "不动作"
        tok = (r.get("tokens") or {}).get("total") or "-"
        verdict = "PASS" if r["ok"] else "FAIL"
        print(f"{_pad(r['id'], 6)}{_pad(_clip(r['ask'], 24), 26)}"
              f"{_pad(_clip(calls, 32), 34)}{_pad(r.get('elapsed_s') or '-', 7)}{_pad(tok, 6)}{verdict}")
        if not r["ok"] and r["why"]:
            print(f"      └─ {r['why']}")
        if not r["ok"] and r.get("reply"):
            print(f"      └─ 模型说：{_clip(r['reply'], 60)}")
        if not r["ok"] and r.get("note"):
            print(f"      └─ 考点：{r['note']}")

    print("-" * 100)
    print(f"正确率  {summary['passed']}/{summary['total']} = {summary['rate'] * 100:.1f}%")
    if summary["tokens_avg"] is not None:
        print(f"单轮 token  均值 {summary['tokens_avg']}  P95 {summary['tokens_p95']}  "
              f"最大 {summary['tokens_max']}  （{summary['tokens_samples']} 条有 usage）")
        if summary["tokens_max"] and summary["tokens_max"] > 3000:
            print("  ! 有单轮超过 3000 token，S12 的预算不达标：先看是不是 max_chars 太大")
    if summary["elapsed_avg_s"] is not None:
        print(f"单轮耗时  均值 {summary['elapsed_avg_s']}s  最大 {summary['elapsed_max_s']}s"
              "（这是 LLM 决策耗时，不含语音与动作）")


# ---------------------------------------------------------------- main
def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(
        description="大模型工具调用基准（S11 正确率 / S12 token）",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="用例在 tools/tool_cases.yaml，增删只改那个文件。")
    ap.add_argument("--cases", type=Path, default=DEFAULT_CASES, help="用例表路径")
    ap.add_argument("--cfg", default=None, help="settings.yaml 路径")
    ap.add_argument("--only", default=None, help="只跑编号以它开头的用例，如 A0")
    ap.add_argument("--repeat", type=int, default=1, help="每条用例重复几次（看稳定性）")
    ap.add_argument("--json", type=Path, default=None, help="把结果写成 JSON 存档")
    ap.add_argument("--all", action="store_true", help="打印全部用例，不只是失败的")
    ap.add_argument("--no-cloud", action="store_true", help="不联网，用本地规则跑（验证脚本自身）")
    ap.add_argument("--validate", action="store_true",
                    help="只校验用例表结构，不调用模型（CI 用，不需要 key）")
    ap.add_argument("--min-pass", type=float, default=0.0,
                    help="正确率低于这个值就退出码 1，如 0.8")
    a = ap.parse_args(argv)

    cases, scene = load_cases(a.cases)
    if a.only:
        cases = [c for c in cases if str(c.get("id", "")).startswith(a.only)]
        if not cases:
            raise SystemExit(f"--only {a.only} 没匹配到任何用例")

    if a.validate:
        # 只证明「用例表没写错」：工具名都在白名单里、结构齐全、id 不重复。
        # 放在 CI 里，谁加用例时手滑把 arm.point_at 写成 arm_point_at 会被当场拦下。
        groups: dict[str, int] = {}
        for c in cases:
            groups[str(c.get("id", "?"))[0]] = groups.get(str(c.get("id", "?"))[0], 0) + 1
        print(f"[validate] {a.cases.name}：{len(cases)} 条用例，桌面物品 {len(scene)} 个")
        print("[validate] 分组：" + "  ".join(f"{k}={v}" for k, v in sorted(groups.items())))
        print("[validate] 结构、工具名、id 唯一性全部通过")
        return 0

    cfg_all = settings.load(a.cfg)
    bcfg = dict(settings.get(cfg_all, "brain", {}) or {})
    if a.no_cloud:
        brain: Any = StubBrain()
        print("[bench] --no-cloud：用本地规则跑，正确率不代表模型能力")
    else:
        brain = DashScopeBrain(bcfg)
        # 先探一次 key，别等 20 条用例全部"调用失败"才发现没配。
        # _headers() 会走和正式请求完全一样的取 key 逻辑（环境变量 → 配置 → 本机 DPAPI）。
        try:
            brain._headers()
        except BrainUnavailable as exc:
            raise SystemExit(f"[bench] 环境问题：{exc}\n"
                             "  设好 DASHSCOPE_API_KEY 再跑，或先用 --validate 只校验用例表")
        print(f"[bench] 模型 {bcfg.get('model', 'qwen-plus')}  "
              f"用例 {len(cases)} 条  重复 {a.repeat} 次")

    results: list[dict] = []
    for case in cases:
        for _ in range(max(1, a.repeat)):
            results.append(run_case(case, brain, scene, bcfg))

    summary = summarize(results)
    report(results, summary, a.all)

    if a.json:
        a.json.parent.mkdir(parents=True, exist_ok=True)
        a.json.write_text(json.dumps({
            "ts": time.strftime("%Y-%m-%d %H:%M:%S"),
            "model": bcfg.get("model", "qwen-plus") if not a.no_cloud else "stub",
            "summary": summary,
            "results": results,
        }, ensure_ascii=False, indent=2), encoding="utf-8")
        print(f"[file] 已写 {a.json}")

    if a.min_pass and summary["rate"] < a.min_pass:
        print(f"\n正确率 {summary['rate'] * 100:.1f}% 低于要求 {a.min_pass * 100:.0f}%")
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
