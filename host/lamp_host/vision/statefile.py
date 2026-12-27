"""把「最新一帧」视觉结果写成单个 JSON 文件，供其他进程轮询。

``--jsonl`` 是追加流（一帧一行，适合回放/分析）；这个模块写的是**只保留最新一帧**的
状态文件：每秒整份覆盖一次，外部程序（面板、行为层、大模型工具）随时读到的都是完整 JSON。

写入用「临时文件 + ``os.replace``」保证原子性：读的一方不会读到写了一半的内容。
"""
from __future__ import annotations

import json
import math
import os
import tempfile
import time
from pathlib import Path
from typing import Any


def read_detections(path: str | os.PathLike, now: float | None = None, *, frame=None) -> list[dict] | None:
    """读取 ``vision.demo --state`` 写出的最新状态，返回到世界状态用的物品列表。

    严格模式：带 frame/unit/valid/n_points 的标定结果，要求 desk/cm、valid 且 n_points>=30。
    临时放宽：旧近似坐标（无这些字段，z=0）按 approx 收下供查询，但不能用于照射；
    ``mode=approx`` 的载荷也按同一规则收下。过期（>2.5s）或损坏返回 None。
    """
    try:
        payload = json.loads(Path(path).read_text(encoding="utf-8"))
        stamp = payload["ts"]
        detections = payload["detections"]
    except (OSError, ValueError, TypeError, KeyError):
        return None
    now = time.time() if now is None else now
    if (type(stamp) not in (int, float) or not -0.5 <= now - stamp <= 2.5
            or not isinstance(detections, list)):
        return None
    if frame is not None:
        frame.update(payload)
    # 感知层仍读 frame.detections；照射只读同一帧的记忆快照。
    memory = "memory" in payload
    if memory:
        detections = payload["memory"]
        if not isinstance(detections, list):
            return None
    objects = []
    for item in detections:
        if not isinstance(item, dict):
            continue
        name = item.get("name")
        if not isinstance(name, str) or not name.strip():
            continue
        xyz = [item.get(axis) for axis in "xyz"]
        finite = all(type(v) in (float, int) and math.isfinite(v) for v in xyz)
        has_schema = any(key in item for key in ("frame", "unit", "valid", "n_points", "mode"))
        if has_schema:
            if item.get("frame") != "desk" or item.get("unit") != "cm":
                continue
            approx = item.get("mode") == "approx"
            if approx:
                valid = finite
            else:
                valid = (item.get("valid") is True and type(item.get("n_points")) is int
                         and item["n_points"] >= 30 and finite)
        else:
            # 旧近似载荷：只有 name/x/y/z（z 恒为 0），没有标定字段。
            approx = True
            valid = finite
        if not valid and not has_schema:
            continue
        metadata = {}
        if memory:
            elapsed = max(0., now-stamp)
            age, since, ttl = item.get("age_s"), item.get("coord_age_s"), item.get("ttl_s")
            if not all(type(v) in (float, int) and math.isfinite(v) and v >= 0
                       for v in (age, ttl)) or age+elapsed >= ttl:
                continue
            status = item.get("status")
            valid = (valid and item.get("stable") is True and not approx
                     and status in ("stable", "depth_lost", "missing", "occluded")
                     and type(since) in (float, int) and 0 <= since+elapsed < ttl)
            metadata = dict(status=status, age_s=round(age+elapsed, 2),
                            coord_age_s=round(since+elapsed, 2) if valid else None)
            size = item.get("size_cm")
            if type(size) in (int, float) and 1 <= size <= 120:
                metadata["size_cm"] = size
            motion = item.get("motion_xyz")
            if (status == "moving" and not approx and item.get("mode") == "depth"
                    and age == 0 and 0 <= now-stamp <= .8 and type(item.get("n_points")) is int and item["n_points"] >= 30
                    and isinstance(motion, list) and len(motion) == 3
                    and all(type(v) in (float,int) and math.isfinite(v) for v in motion)):
                metadata["motion_xyz"] = tuple(motion)
        objects.append(dict(zip("xyz", xyz if valid else (None,) * 3),
                            name=name.strip(), valid=valid, approx=approx, **metadata,
                            **({ 'id': str(item['id']), 'stable': item.get('stable') }
                               if frame is not None and 'id' in item else {})))
    return objects if memory or objects or not detections else None


def _replace_with_retry(tmp_name: str, target: Path) -> None:
    """Windows 上目标文件正被其他进程打开时 os.replace 会抛 PermissionError
    （对方打开时没有 FILE_SHARE_DELETE）。读取只占几毫秒，短暂重试即可成功。"""
    for attempt in range(6):
        try:
            os.replace(tmp_name, target)
            return
        except PermissionError:
            if attempt == 5:
                raise
            time.sleep(0.02 * (attempt + 1))


def write_bytes(path: str | os.PathLike, data: bytes) -> Path:
    """把一段字节（如面板用的 JPEG 帧）原子写到 ``path``。"""
    target = Path(path)
    target.parent.mkdir(parents=True, exist_ok=True)
    fd, tmp_name = tempfile.mkstemp(prefix=target.name + ".", suffix=".tmp",
                                    dir=str(target.parent))
    try:
        with os.fdopen(fd, "wb") as fh:
            fh.write(data)
            fh.flush()
            os.fsync(fh.fileno())
        _replace_with_retry(tmp_name, target)
    except BaseException:
        try:
            os.unlink(tmp_name)
        except OSError:
            pass
        raise
    return target


def write_state(path: str | os.PathLike, payload: Any, *, indent: int | None = None) -> Path:
    """把 ``payload`` 原子地写到 ``path``，返回实际路径。

    * 父目录不存在会自动建；
    * 先写同目录临时文件、``fsync`` 后再 ``os.replace``，失败时清理临时文件；
    * ``indent=None`` 写紧凑单行，``indent=2`` 写给人看。
    """
    target = Path(path)
    target.parent.mkdir(parents=True, exist_ok=True)
    fd, tmp_name = tempfile.mkstemp(prefix=target.name + ".", suffix=".tmp",
                                    dir=str(target.parent))
    try:
        with os.fdopen(fd, "w", encoding="utf-8", newline="\n") as fh:
            json.dump(payload, fh, ensure_ascii=False, indent=indent)
            fh.write("\n")
            fh.flush()
            os.fsync(fh.fileno())
        _replace_with_retry(tmp_name, target)
    except BaseException:
        try:
            os.unlink(tmp_name)
        except OSError:
            pass
        raise
    return target
