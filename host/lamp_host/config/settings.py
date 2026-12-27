"""配置加载。全局只有这一处读 yaml，别在模块里散着 open()。"""
from __future__ import annotations

import os
from pathlib import Path
from typing import Any

DEFAULT_PATH = Path(__file__).resolve().parents[2] / "config" / "settings.yaml"


def _read(path: Path) -> dict[str, Any]:
    import yaml

    with path.open(encoding="utf-8") as f:
        return yaml.safe_load(f) or {}


def load(path: str | os.PathLike | None = None) -> dict[str, Any]:
    p = Path(path or os.environ.get("LAMP_CFG") or DEFAULT_PATH)
    cfg = _read(p)
    # 热点只覆盖设备地址，语音、视觉、标定和安全参数始终沿用同一份配置。
    if p.name == "settings.hotspot.yaml":
        base = _read(p.with_name("settings.yaml"))
        for key, value in cfg.items():
            if isinstance(value, dict) and isinstance(base.get(key), dict):
                base[key].update(value)
            else:
                base[key] = value
        cfg = base
    cfg["_path"] = str(p)
    return cfg


def get(cfg: dict, dotted: str, default: Any = None) -> Any:
    cur: Any = cfg
    for part in dotted.split("."):
        if not isinstance(cur, dict) or part not in cur:
            return default
        cur = cur[part]
    return cur
