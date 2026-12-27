# Astra Pro Windows 真机依赖

在仓库根目录打开 PowerShell，使用 64 位 Python。脚本从 Orbbec 和 Ultralytics 官方地址下载固定版本，解包 SDK 和驱动到 `host\runs\astra-pro-deps`，把权重放到 `host`。可用 `-Proxy 'http://127.0.0.1:7890'` 指定代理。

```powershell
powershell -NoProfile -ExecutionPolicy Bypass -File .\tools\setup_astra_pro.ps1
```

脚本提供 OpenNI SDK **2.3.0.86-beta6**、Astra Windows 驱动 **4.3.0.22**、YOLO11n 检测和姿态权重。也可以从 [Orbbec OpenNI SDK](https://www.orbbec.com/developers/openni-sdk/) 或 [Ultralytics v8.3.0 权重](https://github.com/ultralytics/assets/releases/tag/v8.3.0) 手动下载。SDK 和驱动由厂商提供。

1. 运行脚本输出的 `SensorDriver_V4.3.0.22.exe`，按安装程序提示完成安装，再连接 Astra Pro。
2. 安装 Python 依赖。需要 NVIDIA GPU 加速时，先按 [PyTorch 官网](https://pytorch.org/get-started/locally/) 选择与本机兼容的版本。
3. 将下面的示例路径替换为脚本输出的 `OPENNI2_REDIST`。如需让标定和建图工具一起复用此路径，可在当前 PowerShell 设置这两个环境变量。

```powershell
Set-Location host
python -m pip install -r requirements.txt
$env:OPENNI2_REDIST = '脚本输出的 SDK libs 目录'
$env:OPENNI2_DRIVERS = Join-Path $env:OPENNI2_REDIST 'OpenNI2\Drivers'
python -X utf8 tools\openni_probe.py --dll-dir $env:OPENNI2_REDIST --frames 10
```

探针能读到深度后，按 [S02 视觉常用操作](S02视觉常用操作.md) 在现场标定，再跑识别预览。每套桌面和相机机位都有自己的外参，首次使用时需自行生成 `host\calib\latest_T.json`。
