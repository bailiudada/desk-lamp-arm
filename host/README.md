# 台灯上位机

从根目录的 [启动台灯.cmd](../启动台灯.cmd) 启动。选 1 做本次手机标定并开启全部功能，选 2 直接连真机调试，选 3 离线模拟，选 4 自检。已经运行时再次打开会复用面板。切换模式请先点「停止全部」。

## 运行链路

- `lamp_host/launcher.py` 管理本轮标定、视觉进程和运行时。标定取消或失败时不会复用上次结果。
- `lamp_host/voice/` 使用电脑麦克风、流式听写、动态热词及 CosyVoice / Windows 播报。
- `lamp_host/brain/agent.py` 是语义决策入口。模型接收可选物品 ID 和工具清单，返回严格校验的 `Decision`。执行结果独立生成回执，失败不会触发本地口令替代。
- `lamp_host/vision/` 维护物品、人体和深度信息。`perception.py` 生成主动提醒，`aim.py` 和 `tracking.py` 在本机完成照射、聚光、跟踪及微调。
- `lamp_host/panel/` 提供浏览器操作和手机控制。`tools/arm_viewer/` 嵌入 `/viewer/`，实际预设位于 `presets/`。

## 配置

公共参数在 `config/settings.yaml`。启动菜单使用 `config/settings.hotspot.yaml`，它只覆盖 `device.host`，其它值从同目录的公共配置读取。指定其它名称的 `--cfg` 文件仍按独立配置读取。实际启动的各子进程通过 `LAMP_CFG` 读取同一配置。

云端凭据沿用现有本机配置。调试模式和离线模拟禁用云端对话、录音和主动感知。演示场景使用固定文案，可从手机手动触发。

## 控制链路与协议

`DeviceLink` 是唯一的下行入口，支持 TCP（`ReconnectingTcpTransport`）与 USB 串口（`SerialTransport`，115200，DTR/RTS 置低避免复位）。

每条文本命令回一行哨兵：

```
pose 15 0 10 -40 1500
OK pose
```

失败为 `ERR <cmd>`。异步消息为 `EVT <name> [args...]`，`_cmd()` 与 `poll()` 都会解析并分发给订阅者。常用方法：

| 方法 | 下发命令 | 说明 |
|---|---|---|
| `status()` | `status` | 解析模式、位姿、灯光、网络、L4 等 |
| `pose(x,y,z,pitch,ms)` | `pose X Y Z PITCH T` | 输入桌面系坐标，内部减 `h` 并做安全边界检查 |
| `joint(base,shoulder,elbow,wrist,ms)` | `joint B S E W T` | 关节角运动 |
| `read_focus()` | `servo` | 回读 2 号舵机的原始位置 0–1000 |
| `preset_focus(target, move_ms)` | `servo 2 POS T` | 聚光位置 0–900，数值越大越集中，运动时长 200–5000 ms |
| `action(name)` | `action NAME` | 播放动作 |
| `light(brightness,cct)` | `light BRI CCT` | 静态亮度 0–200，色温 0–100（0 暖，100 冷），均为整数 |
| `light_mode(mode,brightness)` | `lightmode MODE BRI` | 8 种场景灯效，模式为 white/warm/night/breath/rainbow/ocean/warning/sleep |
| `mode(name)` | `mode NAME` | manual/idle/follow/alert/talk |
| `event(kind,x,y,z)` | `event KIND X Y Z` | object/lost/hunch/posture/voice/voiceend |
| `sync()` / `stop()` / `home()` | `sync` / `stop` / `home` | 位姿对齐 / 急停 / 回零 |

`status()` 返回 `ArmState`（mode、busy、light_bri/cct、bri_max、light_module、pose_known、net、l4 等）。

主面板与 3D 预设支持 0–900 的整数聚光位置。手机和语音使用 0、400、900 三档，兼容旧命令的 800。自动跟踪与既有表演沿用原来的 0、400、800。详见[手动调节光斑聚散](lamp_host/panel/README.md#手动调节光斑聚散)。

亮度按整数原值传递。原命令、快捷档、预设与表演的数值不变。语音说「亮度 100」下发 100，说「百分之五十」按当前上限换算，新主控下发 100，旧主控下发 50。

升级时先烧录 [ESP32-C3 灯板](../esp32c3/README.md)，再烧录 [ESP32 主控](../esp32/README.md)，最后重启上位机。新版主控 `status` 应返回 `bri_max=200`。上位机连接此前报告 255 的主控时也只允许 0–200。缺少上限字段的旧主控保留 0–100。灯板没有 UART 回执，不能从主控状态判断灯板是否已升级。满亮前检查[灯板供电](../docs/硬件与接线.md)第七节。

## 验收与扩展

在 `host` 目录执行 `python -X utf8 -m unittest discover -s tests -v`。设备模拟器位于 `tests/fake_device.py`，仅在内存中生成主控回执。

- [云端决策与主动感知](docs/云端决策与主动感知.md)
- [3D 调试、落点和聚光](tools/arm_viewer/README.md)
- [面板接口](lamp_host/panel/README.md)

## 手机展示遥控

1. 电脑和台灯连接同一部手机的热点。确认 `config/settings.hotspot.yaml` 的 `device.host` 是台灯当前 IP。
2. 双击项目根目录的「启动台灯.cmd」，按 1 或等 5 秒，做完本轮手机标定后启动全部功能。只需调试或展示时按 2，离线预览按 3。主面板顶部可直接打开 3D 调试和手机遥控，3D 页面使用同一条主控连接。
3. 在电脑打开 http://127.0.0.1:8080/show 。匹配台灯网段时自动生成二维码，否则选择电脑无线网卡并点击「开启手机遥控」。用手机浏览器扫码，或手动打开显示的地址并输入四位配对码。只在可信热点使用，二维码和配对码不要投屏。
4. 「展示场景」通过电脑音箱播报固定中文文案，配合动作、聚光和灯光。主控离线时仅播报。手动提醒不写入真实感知记录，简短提醒配置在 `lamp_host/panel/show.py`，多段表演配置在 `lamp_host/panel/performances.py`。「动作库」加载内置和自定义预设，「灯光设置」可以微调光斑位置、亮度、色温和聚光。跟踪时点「居中」即可清除光斑偏移。
5. 急停会请求停止运动、取消跟踪并阻止当前展示播报结束后继续发动作。手机网络断开时无法保证送达。结束后点击电脑端「关闭遥控并撤销配对」，也可点击「停止全部」退出本轮所有服务。

热点切换后重新选择网卡并换码。手机打不开时检查热点是否隔离设备，以及 Windows 防火墙是否允许该热点访问电脑 TCP 8088。电脑调试端口 8080 无需对局域网开放。
