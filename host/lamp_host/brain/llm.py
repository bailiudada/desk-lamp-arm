"""I3 的真实实现：阿里百炼 DashScope，**直接打 HTTP 接口**，不依赖任何 SDK。

为什么不用 dashscope 包
-----------------------
* 组里每台机器都要多装一个包，还带一堆传递依赖；用 ``urllib`` 零依赖就能跑。
* SDK 把 HTTP 状态码包成对象，出问题只能看到 ``status_code=400``，看不到服务端原话。
  自己发请求能把 ``error.message`` 原样打出来，调 prompt 时省一半时间。
* 换供应商（OpenAI / 通义私有化 / 学校网关）只改 ``base_url``，代码不动。

接口（OpenAI 兼容模式）
-----------------------
    POST https://dashscope.aliyuncs.com/compatible-mode/v1/chat/completions
    Authorization: Bearer <DASHSCOPE_API_KEY>
    {
      "model": "qwen-plus",
      "messages": [...],
      "tools": [...],
      "temperature": 0.6
    }
    -> {"choices":[{"message":{"content":"...","tool_calls":[...]}}],"usage":{...}}

三条边界，写死在代码里
----------------------
1. **不拼上下文。** messages 一律由 ``ContextManager`` 组装后放进 ``ctx.history``。
2. **不碰舵机。** 只产出 ToolCall，落不落地由 runtime 决定，越界由 DeviceLink 拦。
3. **不吞失败。** 没 key / 断网 / 限流 / 5xx 一律抛 ``BrainUnavailable``，由 ``FallbackBrain`` 降级。
"""
from __future__ import annotations

import json
import os
import time
import urllib.error
import urllib.request
from typing import Any

from .brain import TOOL_SCHEMAS, Plan, ToolCall, api_name_to_tool

# provider -> OpenAI 兼容端点。加新供应商只在这张表里加一行。
BASE_URLS = {
    "aliyun": "https://dashscope.aliyuncs.com/compatible-mode/v1",
    "dashscope": "https://dashscope.aliyuncs.com/compatible-mode/v1",
    "openai": "https://api.openai.com/v1",
    "local": "http://127.0.0.1:8000/v1",          # vLLM / Ollama 之类
}

# 这些状态码值得重试一次：限流和网关抖动，等半秒往往就过了
_RETRYABLE = {429, 500, 502, 503, 504}


class BrainUnavailable(RuntimeError):
    """云端不可用。runtime / FallbackBrain 捕获后必须降级，不许往上抛到主循环。"""

    def __init__(self, message: str, status: int | None = None,
                 retryable: bool = False):
        super().__init__(message)
        self.status = status
        self.retryable = retryable


class DashScopeBrain:
    """百炼 qwen-plus（OpenAI 兼容接口）。同步阻塞，超时由 urlopen 控制。"""

    def __init__(self, cfg: dict[str, Any] | None = None,
                 api_key: str | None = None):
        cfg = cfg or {}
        self.provider = str(cfg.get("provider", "aliyun")).lower()
        self.model = cfg.get("model", "qwen-plus")
        self.temperature = float(cfg.get("temperature", 0.6))
        self.timeout_s = float(cfg.get("timeout_s", 8.0))
        self.max_tokens = cfg.get("max_tokens")
        self._base = (cfg.get("base_url") or BASE_URLS.get(self.provider)
                      or BASE_URLS["aliyun"]).rstrip("/")
        self._key = (api_key or cfg.get("api_key")
                     or os.environ.get("DASHSCOPE_API_KEY")
                     or os.environ.get("OPENAI_API_KEY") or "").strip()
        self.last_usage: dict = {}       # {"prompt_tokens","completion_tokens","total_tokens"}

    # ---------------- HTTP ----------------
    @property
    def endpoint(self) -> str:
        return f"{self._base}/chat/completions"

    def _headers(self) -> dict[str, str]:
        if not self._key:
            raise BrainUnavailable(
                "没有 API key：设环境变量 DASHSCOPE_API_KEY，或在 settings.yaml 填 brain.api_key")
        return {
            "Authorization": f"Bearer {self._key}",
            "Content-Type": "application/json",
            "Accept": "application/json",
            # 百炼建议带上，方便在控制台按应用看调用量与费用
            "User-Agent": "lamp-host/0.3",
        }

    def _post(self, payload: dict) -> dict:
        body = json.dumps(payload, ensure_ascii=False).encode("utf-8")
        req = urllib.request.Request(self.endpoint, data=body,
                                     headers=self._headers(), method="POST")
        try:
            with urllib.request.urlopen(req, timeout=self.timeout_s) as resp:
                raw = resp.read().decode("utf-8", "replace")
        except urllib.error.HTTPError as exc:
            detail = exc.read().decode("utf-8", "replace")[:400]
            raise BrainUnavailable(
                f"HTTP {exc.code} {self.endpoint} -> {detail}",
                status=exc.code, retryable=exc.code in _RETRYABLE) from exc
        except urllib.error.URLError as exc:
            raise BrainUnavailable(f"网络不可达 {self.endpoint}: {exc.reason}",
                                   retryable=True) from exc
        except TimeoutError as exc:
            raise BrainUnavailable(f"请求超时 {self.timeout_s}s", retryable=True) from exc

        try:
            return json.loads(raw)
        except json.JSONDecodeError as exc:
            raise BrainUnavailable(f"应答不是 JSON: {raw[:200]}") from exc

    # ---------------- 解析 ----------------
    @staticmethod
    def _parse(data: dict) -> Plan:
        if isinstance(data.get("error"), dict):        # 有些网关 200 里塞 error
            err = data["error"]
            raise BrainUnavailable(f"{err.get('code', '')} {err.get('message', '')}".strip())

        choices = data.get("choices") or []
        if not choices:
            raise BrainUnavailable(f"应答没有 choices: {str(data)[:200]}")
        msg = choices[0].get("message") or {}

        calls: list[ToolCall] = []
        for tc in (msg.get("tool_calls") or []):
            fn = tc.get("function") or {}
            raw = fn.get("arguments") or "{}"
            try:
                args = json.loads(raw) if isinstance(raw, str) else dict(raw)
            except json.JSONDecodeError:
                args = {}                              # 参数坏了当无参，别整轮丢掉
            if not isinstance(args, dict):
                args = {}
            calls.append(ToolCall(api_name_to_tool(fn.get("name", "")), args))

        text = (msg.get("content") or "").strip()
        if not calls and not text:
            raise BrainUnavailable("模型既没调工具也没说话")
        return Plan(calls=calls, reply=text, confidence=0.85 if calls else 0.6)

    # ---------------- 对外 ----------------
    def handle(self, utterance: str, ctx) -> Plan:
        messages = list(getattr(ctx, "history", None) or [])
        if not messages:
            messages = [{"role": "user", "content": utterance}]
        elif not any(m.get("role") == "user" and m.get("content") == utterance
                     for m in messages[-2:]):
            messages.append({"role": "user", "content": utterance})

        payload: dict[str, Any] = {
            "model": self.model,
            "messages": messages,
            "tools": TOOL_SCHEMAS,
            "tool_choice": "auto",
            "temperature": self.temperature,
        }
        if self.max_tokens:
            payload["max_tokens"] = int(self.max_tokens)

        last: BrainUnavailable | None = None
        for attempt in range(2):                       # 限流/网关抖动重试一次
            try:
                data = self._post(payload)
                self.last_usage = data.get("usage") or {}
                return self._parse(data)
            except BrainUnavailable as exc:
                last = exc
                if not exc.retryable or attempt == 1:
                    raise
                time.sleep(0.5)
        raise last or BrainUnavailable("未知失败")


class FallbackBrain:
    """云端优先、失败静默降级到本地 Stub 的组合。runtime 默认用这个。

    降级只发生一次并留痕：``last_error`` 给面板显示，``degraded`` 给日志。
    网络恢复后调 ``reset()`` 才会再试云端——否则每一轮都白等一个 8s 超时。
    """

    def __init__(self, primary: Any, fallback: Any):
        self.primary = primary
        self.fallback = fallback
        self.degraded = False
        self.last_error = ""

    def handle(self, utterance: str, ctx) -> Plan:
        if self.primary is not None and not self.degraded:
            try:
                return self.primary.handle(utterance, ctx)
            except BrainUnavailable as exc:
                self.degraded = True
                self.last_error = str(exc)
                print(f"[brain] 云端不可用，降级到本地规则：{exc}")
            except Exception as exc:                   # 未知异常也不许拖垮主循环
                self.degraded = True
                self.last_error = f"{type(exc).__name__}: {exc}"
                print(f"[brain] 云端异常，降级到本地规则：{self.last_error}")
        return self.fallback.handle(utterance, ctx)

    def reset(self) -> None:
        """网络恢复后由面板或定时任务调用，允许再试云端。"""
        self.degraded = False
        self.last_error = ""
