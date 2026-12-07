"""I4 的云端部分：阿里云智能语音交互（NLS），直接打 HTTP 接口，零第三方依赖。

用到的三个接口
--------------
1. **取 Token**（RPC 风格签名，HMAC-SHA1）
       GET https://nls-meta.cn-shanghai.aliyuncs.com/
           ?Action=CreateToken&Version=2019-02-28&AccessKeyId=...&Signature=...
       -> {"Token": {"Id": "xxxx", "ExpireTime": 1730000000}}
   Token 有效期 24 小时，这里缓存到过期前 5 分钟再换。

2. **一句话识别**（≤60s 的短音频，适合"一句话控制"）
       POST https://nls-gateway-cn-shanghai.aliyuncs.com/stream/v1/asr?appkey=...&format=pcm&sample_rate=16000
       X-NLS-Token: <token>
       body = 裸 PCM（16bit 单声道）
       -> {"status":20000000, "result":"把灯调暖一点"}

3. **语音合成**
       POST https://nls-gateway-cn-shanghai.aliyuncs.com/stream/v1/tts
       X-NLS-Token: <token>
       {"appkey":"...","text":"好的","format":"wav","sample_rate":16000,"voice":"xiaoyun"}
       -> 二进制 wav（失败时返回 JSON，靠 Content-Type 区分）

为什么不用官方 SDK：同 ``brain/llm.py``，少一个依赖、错误信息看得见、换 region 只改 URL。

注意：这套用的是 **AccessKey**（不是百炼的 API key），在阿里云控制台「访问控制 RAM」里建，
建议只授 `AliyunNLSFullAccess`，不要用主账号的 AccessKey。
"""
from __future__ import annotations

import base64
import hashlib
import hmac
import json
import os
import time
import urllib.error
import urllib.parse
import urllib.request
import uuid
from datetime import datetime, timezone
from typing import Any

from ..cloud import cloud_open


class NlsError(RuntimeError):
    """语音服务不可用：没配 AccessKey / 鉴权失败 / 网络断 / 配额用尽。"""


def _percent_encode(value: str) -> str:
    """RFC 3986 编码。阿里云签名要求空格是 %20、星号是 %2A、波浪号保持 ~。"""
    return urllib.parse.quote(str(value), safe="~")


class NlsToken:
    """CreateToken 的客户端。线程内共享一个实例，别每次请求都换 token。"""

    def __init__(self, access_key_id: str, access_key_secret: str,
                 region: str = "cn-shanghai", timeout: float = 5.0):
        self.ak_id = access_key_id.strip()
        self.ak_secret = access_key_secret.strip()
        self.region = region
        self.timeout = timeout
        self._token = ""
        self._expire_at = 0.0

    def _sign(self, params: dict[str, str]) -> str:
        canonical = "&".join(
            f"{_percent_encode(k)}={_percent_encode(v)}"
            for k, v in sorted(params.items()))
        string_to_sign = "GET&%2F&" + _percent_encode(canonical)
        digest = hmac.new((self.ak_secret + "&").encode("utf-8"),
                          string_to_sign.encode("utf-8"), hashlib.sha1).digest()
        return base64.b64encode(digest).decode("utf-8")

    def get(self) -> str:
        if self._token and time.time() < self._expire_at - 300:
            return self._token
        if not self.ak_id or not self.ak_secret:
            raise NlsError("没有配置 AccessKey：填 settings.yaml 的 voice.access_key_id/secret")

        params = {
            "AccessKeyId": self.ak_id,
            "Action": "CreateToken",
            "Format": "JSON",
            "RegionId": self.region,
            "SignatureMethod": "HMAC-SHA1",
            "SignatureNonce": uuid.uuid4().hex,
            "SignatureVersion": "1.0",
            "Timestamp": datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ"),
            "Version": "2019-02-28",
        }
        params["Signature"] = self._sign(params)
        url = ("https://nls-meta.cn-shanghai.aliyuncs.com/?"
               + "&".join(f"{_percent_encode(k)}={_percent_encode(v)}"
                          for k, v in params.items()))
        try:
            with cloud_open(url, timeout=self.timeout) as resp:
                data = json.loads(resp.read().decode("utf-8", "replace"))
        except urllib.error.HTTPError as exc:
            detail = exc.read().decode("utf-8", "replace")[:300]
            raise NlsError(f"取 Token 失败 HTTP {exc.code}: {detail}") from exc
        except (urllib.error.URLError, TimeoutError) as exc:
            raise NlsError(f"取 Token 网络不可达: {exc}") from exc

        token = (data.get("Token") or {}).get("Id")
        if not token:
            raise NlsError(f"取 Token 返回异常: {str(data)[:300]}")
        self._token = token
        self._expire_at = float((data.get("Token") or {}).get("ExpireTime", 0)) or (
            time.time() + 3600)
        return token


class NlsClient:
    """一句话识别 + 语音合成。按调用付费，别在循环里空转调用。"""

    GATEWAYS = {
        "cn-shanghai": "https://nls-gateway-cn-shanghai.aliyuncs.com",
        "cn-beijing": "https://nls-gateway-cn-beijing.aliyuncs.com",
        "cn-shenzhen": "https://nls-gateway-cn-shenzhen.aliyuncs.com",
    }

    def __init__(self, cfg: dict[str, Any]):
        self.appkey = str(cfg.get("appkey", "")).strip()
        self.region = str(cfg.get("region", "cn-shanghai"))
        self.gateway = (cfg.get("gateway") or self.GATEWAYS.get(self.region)
                        or self.GATEWAYS["cn-shanghai"]).rstrip("/")
        if self.region not in self.GATEWAYS or self.gateway not in self.GATEWAYS.values():
            raise ValueError("语音交互仅允许阿里云 NLS 公网网关")
        self.voice = str(cfg.get("tts_voice", "xiaoyun"))
        self.sample_rate = int(cfg.get("sample_rate", 16000))
        self.timeout = float(cfg.get("timeout_s", 8.0))
        self.token = NlsToken(
            str(cfg.get("access_key_id") or os.environ.get("ALIYUN_ACCESS_KEY_ID", "")),
            str(cfg.get("access_key_secret") or os.environ.get("ALIYUN_ACCESS_KEY_SECRET", "")),
            region="cn-shanghai", timeout=self.timeout)

    def _require_appkey(self) -> str:
        if not self.appkey:
            raise NlsError("没有配置 voice.appkey（智能语音交互控制台的项目 Appkey）")
        return self.appkey

    # ---------------- 识别 ----------------
    def asr(self, pcm: bytes, fmt: str = "pcm") -> str:
        """一段短音频（≤60s）转文字。失败抛 NlsError，由上层决定是重试还是当没说。"""
        if not pcm:
            return ""
        appkey = self._require_appkey()
        query = urllib.parse.urlencode({"appkey": appkey, "format": fmt,
                                        "sample_rate": self.sample_rate})
        req = urllib.request.Request(
            f"{self.gateway}/stream/v1/asr?{query}", data=pcm, method="POST",
            headers={"X-NLS-Token": self.token.get(),
                     "Content-Type": "application/octet-stream"})
        try:
            with cloud_open(req, timeout=self.timeout) as resp:
                data = json.loads(resp.read().decode("utf-8", "replace"))
        except urllib.error.HTTPError as exc:
            raise NlsError(f"ASR HTTP {exc.code}: "
                           f"{exc.read().decode('utf-8', 'replace')[:300]}") from exc
        except (urllib.error.URLError, TimeoutError) as exc:
            raise NlsError(f"ASR 网络不可达: {exc}") from exc

        status = data.get("status")
        if status != 20000000:
            raise NlsError(f"ASR 失败 status={status} msg={data.get('message')}")
        return str(data.get("result", "")).strip()

    # ---------------- 合成 ----------------
    def tts(self, text: str, fmt: str = "wav") -> bytes:
        """文本转音频字节。返回 wav（16k 单声道 16bit），可直接丢给播放器。"""
        text = (text or "").strip()
        if not text:
            return b""
        appkey = self._require_appkey()
        body = json.dumps({
            "appkey": appkey, "text": text, "format": fmt,
            "sample_rate": self.sample_rate, "voice": self.voice,
            "volume": 60, "speech_rate": 0, "pitch_rate": 0,
        }, ensure_ascii=False).encode("utf-8")
        req = urllib.request.Request(
            f"{self.gateway}/stream/v1/tts", data=body, method="POST",
            headers={"X-NLS-Token": self.token.get(),
                     "Content-Type": "application/json"})
        try:
            with cloud_open(req, timeout=self.timeout) as resp:
                ctype = resp.headers.get("Content-Type", "")
                payload = resp.read()
        except urllib.error.HTTPError as exc:
            raise NlsError(f"TTS HTTP {exc.code}: "
                           f"{exc.read().decode('utf-8', 'replace')[:300]}") from exc
        except (urllib.error.URLError, TimeoutError) as exc:
            raise NlsError(f"TTS 网络不可达: {exc}") from exc

        if "json" in ctype:                       # 出错时服务端回 JSON 而不是音频
            try:
                err = json.loads(payload.decode("utf-8", "replace"))
            except json.JSONDecodeError:
                err = {"raw": payload[:200].decode("utf-8", "replace")}
            raise NlsError(f"TTS 失败: {err}")
        return payload
