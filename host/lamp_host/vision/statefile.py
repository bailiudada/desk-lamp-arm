"""把「最新一帧」视觉结果写成单个 JSON 文件，供其他进程轮询。

``--jsonl`` 是追加流（一帧一行，适合回放/分析）；这个模块写的是**只保留最新一帧**的
状态文件：每秒整份覆盖一次，外部程序（面板、行为层、大模型工具）随时读到的都是完整 JSON。

写入用「临时文件 + ``os.replace``」保证原子性：读的一方不会读到写了一半的内容。
"""
from __future__ import annotations

import json
import os
import tempfile
from pathlib import Path
from typing import Any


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
        os.replace(tmp_name, target)
    except BaseException:
        try:
            os.unlink(tmp_name)
        except OSError:
            pass
        raise
    return target
