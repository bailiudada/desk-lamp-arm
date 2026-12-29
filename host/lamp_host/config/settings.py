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


def _merge(base: dict[str, Any], overrides: dict[str, Any]) -> dict[str, Any]:
    for key, value in overrides.items():
        if isinstance(value, dict) and isinstance(base.get(key), dict):
            _merge(base[key], value)
        else:
            base[key] = value
    return base


def load(path: str | os.PathLike | None = None) -> dict[str, Any]:
    p = Path(path or os.environ.get("LAMP_CFG") or DEFAULT_PATH)
    cfg = _read(p)
    # 现场配置只覆盖明确指定的键，包括嵌套的深度配置和提醒配置。
    if p.name == "settings.hotspot.yaml":
        cfg = _merge(_read(p.with_name("settings.yaml")), cfg)
    cfg["_path"] = str(p)
    return cfg


def get(cfg: dict, dotted: str, default: Any = None) -> Any:
    cur: Any = cfg
    for part in dotted.split("."):
        if not isinstance(cur, dict) or part not in cur:
            return default
        cur = cur[part]
    return cur
