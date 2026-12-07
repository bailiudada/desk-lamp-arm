# tools/ — 运维与调试工具

这里的东西**不参与运行时**。上位机跑起来只需要 `host/`，固件跑起来只需要 `esp32/`。

## 内容

```
tools/
└── camera/            雄迈 XM530 摄像头的配网、取流验证、参数调试、协议探测
    ├── README.md      ← 脚本清单 + 地址表 + 踩过的坑，先看这个
    ├── *.py *.ps1     11 个脚本
    ├── web/           从摄像头 web 界面抓的前端资源（逆向配置结构用）
    ├── logs/          现场排查日志（"无线驱动没起"的证据）
    └── samples/       调锐度前后的画质对比截图
```

## 串口调试工具不在这里

`serial_cli.py`（串口 / TCP 命令行调试固件）属于固件工程的一部分，放在
`esp32/tools/serial_cli.py`，因为它跟着固件的命令集一起演进。

```bash
# 串口
python esp32/tools/serial_cli.py --port COM10
# 走 WiFi
python esp32/tools/serial_cli.py --tcp lamp.local
```

## 摄像头快速上手

```bash
# 1. 先配网卡（需要管理员 PowerShell），跑完自动扫网段
powershell -ExecutionPolicy Bypass -File tools/camera/camera_net.ps1

# 2. 验证取流
python tools/camera/probe_rtsp.py

# 3. 需要调画质时
python tools/camera/cam_fix.py --fps 25 --sharpness 8

# 收工还原网卡
powershell -ExecutionPolicy Bypass -File tools/camera/camera_net.ps1 -Restore
```
