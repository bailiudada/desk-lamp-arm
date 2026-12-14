"""Orbbec 相机探针：只回答三件事——SDK 装没装、设备认没认、流能不能开。

用法（在 host/ 下）：

    python tools/orbbec_probe.py

把输出整段贴给 S02（李泫铭）。两个可能的包名：

* ``pyorbbecsdk2``：Orbbec 当前主线（v2.1.x），Gemini / Femto / Astra 系列；
  PyPI 上只发布 ``pyorbbecsdk2<版本号>`` 形式的 wheel，装：``pip install pyorbbecsdk2``
* ``pyorbbecsdk``：旧款相机（Astra / Astra Pro）走 GitHub main 分支的 v1，
  PyPI 没有，wheel 从 release 页下载后 pip install 本地文件

所以先 import 两个包名，哪个能出设备就用哪个；都失败也把原因打出来。
"""
from __future__ import annotations

import importlib
import sys


def _safe(fn, *args, default="—"):
    try:
        return fn(*args)
    except Exception as e:                     # noqa: BLE001 - 探针要打全部错误
        return f"<{type(e).__name__}: {e}>"


def _load_sdk():
    for name in ("pyorbbecsdk2", "pyorbbecsdk"):
        try:
            mod = importlib.import_module(name)
        except Exception as e:                 # noqa: BLE001
            print(f"[导入] {name}: 失败（{type(e).__name__}: {e}）")
            continue
        print(f"[导入] {name}: OK，"
              f"__version__={_safe(getattr, mod, '__version__')}，"
              f"文件={_safe(lambda: mod.__file__)}")
        return name, mod
    return None, None


def _print_devices(mod):
    ctx = mod.Context()
    devs = ctx.query_devices()
    n = devs.get_count()
    print(f"[设备] 找到 {n} 台")
    for i in range(n):
        info = devs.get_device_by_index(i).get_device_info()
        print(f"  [{i}] name={_safe(info.get_name)} pid={_safe(info.get_pid)} "
              f"vid={_safe(info.get_vid)} sn={_safe(info.get_serial_number)} "
              f"conn={_safe(info.get_connection_type)}")


def _print_sensors(mod, dev):
    sensors = dev.get_sensor_list()
    n = sensors.get_count()
    print(f"[传感器] {n} 路")
    for i in range(n):
        s = sensors.get_sensor_by_index(i)
        stype = _safe(s.get_type)
        profs = _safe(s.get_stream_profile_list)
        print(f"  [{i}] type={stype} profiles={_safe(profs.get_count) if not isinstance(profs, str) else profs}")
        if isinstance(profs, str):
            continue
        for j in range(min(profs.get_count(), 4)):
            p = profs.get_stream_profile_by_index(j)
            print(f"      {_safe(p.get_width)}x{_safe(p.get_height)} "
                  f"@{_safe(p.get_fps)}fps fmt={_safe(p.get_format)}")


def main() -> int:
    print(f"python={sys.version.split()[0]}  exe={sys.executable}")
    name, mod = _load_sdk()
    if mod is None:
        print("\n[结论] 两个 SDK 都 import 不了。先装 pyorbbecsdk2："
              "\n        python -m pip install pyorbbecsdk2")
        return 1
    try:
        _print_devices(mod)
        devs = mod.Context().query_devices()
        for i in range(devs.get_count()):
            dev = devs.get_device_by_index(i)
            print(f"\n--- 设备 [{i}] ---")
            _print_sensors(mod, dev)
    except Exception as e:                     # noqa: BLE001
        print(f"\n[错误] 枚举设备/流失败：{type(e).__name__}: {e}")
        print("[提示] 换 USB3 口、用随附数据线；Windows 下先看设备管理器有没有 "
              "Orbbec/Depth Camera。Astra Pro 是结构光老款，v2 SDK 不一定支持，"
              "要把这段输出贴给 S02 判断走 v1 还是 v2。")
        return 2

    if devs.get_count() == 0:
        print("\n[结论] SDK 装好了但没设备：检查 USB 线/口，或被别的程序占用。")
        return 3
    print("\n[结论] SDK 和设备都通了；下一步开 vision.depth.enabled 试深度帧。")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
