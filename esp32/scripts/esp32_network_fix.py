"""
给 ESP32 core 3.x 补上 Network 库的包含路径与源文件。

问题：core 3.3.12 的 WiFi 库在 WiFiGeneric.h 里 `#include "Network.h"`，
但它的 library.properties 没有 `depends=` 字段，PlatformIO 的 LDF 因此
不会把 Network 拉进依赖图，编译直接报 "Network.h: No such file or directory"。

为什么不用 platformio.ini 里的 `-I`：SCons 会把 build_flags 里的反斜杠当转义，
`C:\\Users\\...` 会被压成 `Users...`，路径失效（实测）。用 CPPPATH 传字符串
没有这个问题，路径也随平台自动解析，换机器/换系统都不用改。
"""

import os

Import("env")  # noqa: F821  (PlatformIO 注入)

PACKAGE = "framework-arduinoespressif32"
SUBDIR = os.path.join("libraries", "Network", "src")


def add_network_library(env):
    pkg_dir = env.PioPlatform().get_package_dir(PACKAGE)
    if not pkg_dir:
        print("[network-fix] 找不到 %s，跳过" % PACKAGE)
        return

    src = os.path.join(pkg_dir, SUBDIR)
    if not os.path.isdir(src):
        print("[network-fix] 找不到 %s，跳过" % src)
        return

    env.Append(CPPPATH=[src])

    # 若该库的源文件没有被框架归档，需要显式加入编译。
    # 重复编译不会造成符号冲突：静态库按需提取目标文件，我们提供的实现会先满足引用。
    build_dir = os.path.join(env.subst("$BUILD_DIR"), "network_lib")
    env.BuildSources(build_dir, src)


add_network_library(env)
