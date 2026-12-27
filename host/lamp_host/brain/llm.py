"""百炼兼容接口的 HTTP 客户端。决策和回执均由 CloudAgent 生成。"""
from __future__ import annotations

import json
import os
import re
import urllib.error
import urllib.request
from typing import Any

from ..cloud import cloud_open, dashscope_host
from ..voice.paraformer import local_key

_RETRYABLE = {429, 500, 502, 503, 504}


class BrainUnavailable(RuntimeError):
    """云端请求失败，由 CloudAgent 处理。"""

    def __init__(self, message: str, status: int | None = None,
                 retryable: bool = False):
        super().__init__(message)
        self.status = status
        self.retryable = retryable


class DashScopeClient:
    """百炼 qwen-plus（OpenAI 兼容接口）。同步阻塞，超时由 urlopen 控制。"""

    def __init__(self, cfg: dict[str, Any] | None = None,
                 api_key: str | None = None):
        cfg = cfg or {}
        self.provider = str(cfg.get("provider", "aliyun")).lower()
        if self.provider not in ("aliyun", "dashscope"):
            raise ValueError("大模型仅允许阿里云百炼")
        self.model = cfg.get("model", "qwen-plus")
        self.temperature = float(cfg.get("temperature", 0.6))
        self.timeout_s = float(cfg.get("timeout_s", 8.0))
        # qwen3 系列默认带思考链，实测工具调用慢一倍（本次基准均耗时 4.8s → 关闭后 1.0s）。
        # None = 不发送该字段（兼容 qwen-plus 等老模型）；显式 false 才关思考。
        self.enable_thinking = cfg.get("enable_thinking")
        default_host = dashscope_host(os.environ.get("DASHSCOPE_WORKSPACE_ID", "").strip())
        self._base = (cfg.get("base_url") or f"https://{default_host}/compatible-mode/v1").rstrip("/")
        if not re.fullmatch(
                r"https://(?:dashscope\.aliyuncs\.com|[a-z0-9-]+\.cn-beijing\.maas\.aliyuncs\.com)"
                r"/compatible-mode/v1", self._base):
            raise ValueError("大模型地址必须是阿里云百炼北京地域的兼容接口")
        self._key = (api_key or cfg.get("api_key")
                     or os.environ.get("DASHSCOPE_API_KEY") or "").strip()
        self.last_usage: dict = {}       # {"prompt_tokens","completion_tokens","total_tokens"}

    # ---------------- HTTP ----------------
    @property
    def endpoint(self) -> str:
        return f"{self._base}/chat/completions"

    def _headers(self) -> dict[str, str]:
        if not self._key:
            try:
                self._key = local_key()
            except RuntimeError as exc:
                raise BrainUnavailable(str(exc)) from exc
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
            with cloud_open(req, timeout=self.timeout_s) as resp:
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
