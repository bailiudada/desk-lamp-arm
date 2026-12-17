# 机械臂台灯 · Desk Lamp Arm

[![CI](https://github.com/bailiudada/desk-lamp-arm/actions/workflows/ci.yml/badge.svg)](https://github.com/bailiudada/desk-lamp-arm/actions/workflows/ci.yml)
![Python](https://img.shields.io/badge/Python-3.10%2B-3776AB)
![PlatformIO](https://img.shields.io/badge/PlatformIO-ESP32-orange)

桌面台灯形态的五轴机械臂，配独立摄像头、ESP32-C3 圆环灯板和 PC 上位机：能听懂语音、查询桌面物品坐标、控制灯光明暗冷暖与场景灯效，并把灯头指向目标。

仓库只包含**两个固件工程**：

| 固件 | 位置 | 构建方式 | 职责 |
|---|---|---|---|
| 机械臂主控 | `esp32/` | PlatformIO `esp32dev` | 舵机运动、安全限位、动作库、灯光控制、WiFi/串口协议 |
| 圆环灯板 | `esp32c3/LampSerial/` | Arduino（Arduino-ESP32 2.0.12） | 24 颗 NeoPixel 静态调光与 8 种场景灯效 |

机械臂只维护 `esp32dev` 一版，灯板只维护 `LampSerial` 一版。

---

## 1. 项目组成

| 部分 | 硬件/运行位置 | 说明 |
|---|---|---|
| 机械本体 | ESP32-WROOM-32 + 5 个总线舵机（ID 2–6） | 五轴：底座、肩、肘、腕俯仰、腕转；末端灯罩出光 |
| 主控固件 | `esp32/` | 实时与安全：逆解、限位、轨迹流式下发、动作库、行为规则、灯光渐变 |
| 灯板固件 | `esp32c3/LampSerial/` | 24 颗 NeoPixel 灯环：亮度/色温混光 + 8 种灯效（呼吸、彩虹、海洋、警示等） |
| 上位机 | `host/`（PC，Python） | 视觉、语音、大模型、控制链路、Web 面板、3D 调试器、第三周联调入口 |

数据流：

```
麦克风 → 上位机 ASR → 上下文/大模型或本地口令解析 → 设备命令
                                     ↓
                      机械臂主控（TCP 8266 / USB 串口 115200）
                        ├─ 总线舵机 UART1 115200 → ID 2..6
                        └─ 灯板 UART2 9600（GPIO32/33）→ C3 灯板
摄像头 → 上位机视觉 → runs/state.json → 语音/决策查询 → 回复/播报/控制
```

---

## 2. 目录结构

```
台灯项目框架/
├── README.md                     本文件
├── 快速上手.md                    新环境安装与运行入口
├── 启动台灯.cmd                    PC 端总启动入口（双击进菜单：整套服务/语音联调/3D 调试台/自检）
├── 打开第三周联调.cmd              Windows 一键联调菜单（试音/试灯/查坐标/20 轮/离线语音）
├── 打开联合测试.cmd               S03 本机 USB 联合控制台入口
├── esp32/                         机械臂主控固件（PlatformIO）
│   ├── platformio.ini             esp32dev + native 两个环境
│   ├── README.md                  主控架构、引脚、协议、命令表、标定
│   ├── lib/core/                  纯 C++ 控制核心（PC 可测）
│   │   ├── Kinematics.*           正/逆运动学、关节硬限位、L4 参数
│   │   ├── JointMap.*             关节角与舵机位置换算
│   │   ├── MotionPlanner.*        协调运动规划、流式帧节拍
│   │   ├── ActionLibrary.*        命名动作关键帧
│   │   ├── BehaviorRules.*        模式/联动状态机
│   │   └── LightPreset.h          灯光预设表
│   ├── src/
│   │   ├── main.cpp               初始化、双通道输入分流、5ms 主循环
│   │   ├── BoardConfig.h          引脚、串口、端口、版本号
│   │   ├── app/                   LampApp、ArmController、LightController、
│   │   │                          ActionRunner、ConfigStore、EventReporter
│   │   ├── comm/                  CommandService、HostLink、NetLink、FrameCodec
│   │   └── hal/                   BusServo、LightDriver（UART/I2C/空实现）
│   ├── test/test_core/            Unity 单元测试（30 条）
│   └── tools/serial_cli.py        串口/TCP 调试工具
├── esp32c3/
│   ├── LampSerial/LampSerial.ino  灯板 Arduino 固件
│   └── README.md                  灯板引脚、帧协议、灯效参数、编译
├── host/                          上位机（Python 3.10+）
│   ├── README.md                  上位机结构、语音链路、配置、运行
│   ├── requirements.txt           Python 依赖
│   ├── config/
│   │   ├── settings.yaml          默认配置（设备、视觉、语音、大脑、面板、安全限位）
│   │   └── settings.demo.yaml     本机演示配置（假设备/端口 8090）
│   ├── lamp_host/
│   │   ├── runtime.py             组合根：设备连接 + 上下文 + 大脑 + 语音 + 面板
│   │   ├── launcher.py            总启动入口：自检、主控发现、拉起整套服务/语音/调试台
│   │   ├── world.py               桌面系 ↔ 固件系换算
│   │   ├── cloud.py               阿里云地址与 IPv4/HTTPS 连接封装
│   │   ├── link/                  DeviceLink、SerialTransport、USB 灯板/机械臂演示通道
│   │   ├── brain/                 ContextManager、DashScopeBrain/FallbackBrain、StubBrain、工具契约
│   │   ├── voice/                 audio、nls、paraformer、pipeline、speaker、offline、lamp
│   │   ├── voice_demo.py          第三周语音联调入口（说话→查坐标→回复→播报/控制）
│   │   ├── vision/                YOLO 检测/骨架/驼背/跟踪、state.json 输出、scene
│   │   ├── panel/                 S04 Web 面板 + S03 USB 联合控制台
│   │   └── video/source.py        UVC / RTSP 视频源
│   ├── tools/
│   │   ├── arm_viewer/            机械臂 3D 预览与受控下发（FastAPI + three.js）
│   │   ├── tool_bench.py          LLM 工具调用基准
│   │   └── tool_cases.yaml        基准用例
│   ├── docs/02-接口契约.md        模块接口与协议契约
│   └── tests/                     283 条单元测试
├── tools/
│   ├── build_firmware.ps1         主控固件同步到纯英文路径后编译/烧录
│   ├── camera/                    旧网络摄像头历史存档
│   └── README.md
├── docs/
│   ├── 第三周现场联调.md          整机联调、接线、语音链路验收流程
│   ├── S03_工作成果与测试记录.md  语音与大模型模块说明与验证
│   ├── 硬件与接线.md              引脚、供电、舵机、连杆、标定
│   ├── 坐标系规范.md              桌面系/固件系/相机系与物体 schema
│   ├── 排障手册.md                常见故障排查
│   ├── 分工与任务.md              成员分工、文件边界、验收命令
│   ├── Git协作规范.md             分支与提交约定
│   └── 参考材料索引.md
└── 参考/                          任务书与历史资料
```

---

## 3. 系统架构

```mermaid
flowchart LR
    MIC["麦克风"] --> ASR["语音识别<br/>Paraformer / 本地口令"]
    CAM["摄像头"] --> VIS["视觉<br/>YOLO 检测 + 骨架/驼背"]
    VIS --> STATE[("runs/state.json")]
    STATE --> VD["voice_demo.py<br/>查询/回复/控制"]
    ASR --> VD
    VD --> BRAIN["Context + Brain / Stub"]
    BRAIN --> VD
    VD --> SPK["Speaker<br/>云端 CosyVoice / Windows SAPI"]
    VD --> LINK["DeviceLink<br/>TCP 8266 / USB 串口"]
    LINK --> MAIN["ESP32 主控<br/>CommandService → LampApp"]
    MAIN --> ARM["ArmController → 舵机 ID2..6"]
    MAIN --> LGT["LightController → UART2 9600"]
    LGT --> C3["ESP32-C3 灯板<br/>NeoPixel 24"]
    MAIN -.->|"OK/ERR + EVT"| LINK
    VIS -.->|"物体 JSON"| CTX["Runtime / 面板"]
    LINK -.-> CTX
```

### 3.1 机械臂主控固件（ESP32）

- **输入**：USB 串口 115200（UART0）与 WiFi TCP 8266 共用同一套协议；支持二进制 0x55 帧与纯文本命令。
- **命令层**：`CommandService` 解析命令，每条命令以 `OK <cmd>` / `ERR <cmd>` 结尾；异步事件以 `EVT <name> ...` 主动上报。
- **应用层**：`LampApp` 组合 `ArmController`（运动）、`LightController`（灯光渐变/场景/闪烁）、`ActionRunner`（关键帧动作）、`BehaviorRules`（模式与联动）、`ConfigStore`（NVS）、`EventReporter`（EVT）。
- **核心库**：`lib/core` 不依赖 Arduino，可在 PC 上运行 Unity 测试。
- **安全与运行行为**：关节硬限位、可达性逆解校验、流式下发按 `tick_ms` 节流；上电默认打开舵机力矩并尝试同步位姿，同步失败后空闲时低频自愈重试；空闲桌宠动作默认关闭。

### 3.2 灯板固件（ESP32-C3）

- **硬件**：24 颗 NeoPixel（GPIO3），外接按键（GPIO1）与 BOOT 键（GPIO9），USB CDC 调试串口，UART1（RX=GPIO6 / TX=GPIO7，9600 8N1）接主控。
- **两种输入**：主控 UART 定长二进制帧；USB 串口文本命令 `GET` / `MODE <name> [brightness]` / `SET <bri> <warmth>`。
- **渲染**：静态模式按 `CCT ↔ warmth` 混光；场景模式按 `kModes` 调色板和时间曲线逐帧刷新（25ms 节拍）。

### 3.3 上位机（PC）

| 模块 | 职责 |
|---|---|
| `runtime.py` | 组合根：链路连接、上下文、语音/面板线程、事件分发 |
| `link/device_link.py` | 唯一下行通道：文本命令、`OK/ERR` 哨兵、`EVT` 分流、坐标边界校验、`light` / `lightmode`、串口或 TCP 传输 |
| `brain/` | `ContextManager` 世界状态与历史；`DashScopeBrain` 工具调用；`StubBrain` 本地规则兜底 |
| `voice/` | 云端 NLS、Paraformer 流式识别、音频源、TTS 播放、`speaker.py`、`offline.py` 本地口令、`lamp.py` 情景解析 |
| `voice_demo.py` | 第三周链路：识别/文字 → 本地灯控或大脑 → 查 `state.json` 坐标 → `DeviceLink` 下发 → 回复 → 播报，逐轮写 JSONL |
| `vision/` | YOLO11n 检测 + YOLO11n-pose 骨架 + 驼背状态机 + 跟踪；`set_objects` 与 `state.json` 输出；`paper.py` A4 纸面坐标与手机相对纸位置 |
| `panel/` | Web 调试面板（FastAPI/WebSocket/MJPEG）与 USB 联合控制台 |
| `tools/arm_viewer/` | 3D 预览：实时回读、拖拽目标、逆解预览、受控下发（默认只读） |

---

## 4. 硬件与引脚

### 4.1 主控 ESP32（`esp32/src/BoardConfig.h`）

| 功能 | 引脚/参数 |
|---|---|
| 上位机串口 | UART0 USB，115200；兼容 9600 |
| 总线舵机 | UART1：TX=12，RX=35，EN=14，115200；舵机 ID 2..6 |
| 补光灯 UART | UART2：TX=32，RX=33，9600（接灯板 GPIO6/GPIO7） |
| I2C（备用） | SDA=17，SCL=16 |
| 状态 | LED=26，蜂鸣器=27，按键=36（输入） |
| 网络 | WiFi STA + TCP 8266 + mDNS `lamp.local`；无配置时 AP 兜底 `LampArm-XXXX` / `lamp12345` |

### 4.2 舵机与运动学

| 关节 | 舵机 ID | 角度范围 | 作用 |
|---|---|---|---|
| 底座 | 6 | −90 ~ 90 | 左右旋转 |
| 肩 | 5 | 0 ~ 180 | 0° 水平前伸，90° 竖直 |
| 肘 | 4 | −90 ~ 90 | 抬臂高度 |
| 腕俯仰 | 3 | −90 ~ 90 | 灯头俯仰 |
| 腕转 | 2 | −90 ~ 90 | 灯头自转 |

位置换算：`position = 125 + angle × 750 / 180`。

连杆参数（cm）：`L1=2.89`、`L2=10.43`、`L3=8.90`、`L4=17.70`（腕轴到出光口，换灯罩后可通过 `cfg l4` 标定）。`h=12.0 cm` 为桌面到肩轴的竖直距离（`settings.yaml` 的 `world.desk_height_cm`）。

桌面系安全限位（固定）：

| 轴 | 范围 |
|---|---|
| x | 0 ~ 37 cm |
| y | ±37 cm |
| z | 10 ~ 34.2 cm |
| pitch | −77.3 ~ 0° |

### 4.3 圆环灯板（ESP32-C3）

- NeoPixel 24 颗接 GPIO3，单通道上限 50/255（该亮度下整灯静态约 0.3A）。
- 接主控：`PA4/GPIO32 → J4 IO6`，`PA5/GPIO33 → J4 IO7`，`GND → GND`；最终不插 USB 时灯板 5V 从主控或外部 5V 供电并共地。
- 主控 `light BRI CCT` → 灯板 `A5 5A 04 01 BRI CCT SUM`；`lightmode NAME BRI` → `A5 5A 04 02 MODE BRI SUM`。

场景灯效（`lightmode`）：

| 名称 | 编号 | 默认亮度 | 特点 |
|---|---:|---:|---|
| `white` | 0 | 55 | 冷白/白光 |
| `warm` | 1 | 50 | 暖光 |
| `night` | 2 | 20 | 低亮度夜灯 |
| `breath` | 3 | 固定 35 | 暖光呼吸，约 3.6s 周期 |
| `rainbow` | 4 | 固定 60 | 多色呼吸，约 21.6s 周期 |
| `ocean` | 5 | 70 | 蓝青渐变沿灯环流动，约 9s 周期 |
| `warning` | 6 | 85 | 红色警示脉动，约 2.6s 周期 |
| `sleep` | 7 | 35 | 低亮度蓝紫/暖紫渐变，约 18s 周期 |

---

## 5. 协议速查

### 5.1 主控文本命令（串口/TCP 通用，行尾 `\n`）

| 命令 | 作用 |
|---|---|
| `help` / `ver` / `status` | 帮助 / 版本+舵机 / 全局状态 |
| `pose X Y Z PITCH [T]` | 世界坐标运动（固件世界系 cm/度，T 毫秒） |
| `joint B S E W [T]` | 关节角绝对运动（度） |
| `roll DEG` | 腕转自转（2 号舵机） |
| `servo [ID POS [T]]` | 回读全部或单舵机直控（0..1000） |
| `scan [起ID] [止ID]` | 探测总线 |
| `get` / `diag` / `sync` | 位姿 / 自检 / 回读并同步位姿 |
| `home [T]` / `stop` | 回零 / 立即停止 |
| `light BRI CCT` | 静态亮度/色温 0..100（CCT 0 暖 / 100 冷） |
| `lightmode NAME BRI` | 8 种场景灯效，NAME 见上表 |
| `actions` / `action NAME` | 动作表 / 播放动作（home/nod/shake/look_l/look_r/look_c/alert/greet/sigh/sleep/breathe/near） |
| `mode [NAME]` | 查询/设置模式：manual/idle/follow/alert/talk |
| `event TYPE [X Y Z]` | 投递事件：object/lost/hunch/posture/voice/voiceend |
| `cfg` / `cfg l4 CM` / `cfg trim AXIS DEG` / `cfg save` / `cfg reset` | 标定参数读写 |
| `net` / `wifi SSID PASS` | 网络状态 / 配网 |

应答：`OK <cmd>` 或 `ERR <cmd>`。主动事件：`EVT arm.arrived`、`EVT arm.done`、`EVT arm.synced`、`EVT hunch`、`EVT mode`、`EVT say`、`EVT fault`、`EVT net`。

主控没有灯板回执：`OK light` / `OK lightmode` 表示主控已接受并发出 UART 帧。

### 5.2 灯板 UART 帧（主控 → 灯板，9600 8N1）

| 用途 | 7 字节帧 | 校验 |
|---|---|---|
| 静态亮度/色温 | `A5 5A 04 01 BRI CCT SUM` | `SUM = (0x01 + BRI + CCT) & 0xFF` |
| 场景灯效 | `A5 5A 04 02 MODE BRI SUM` | `SUM = (0x02 + MODE + BRI) & 0xFF` |

`BRI`、`CCT` 取 0..100；`MODE` 取 0..7，顺序同场景表。灯板收到合法帧后立即切换；场景模式由灯板自行按时间刷新。

### 5.3 灯板 USB 文本协议（调试，115200）

- `GET` → `LAMP STATE <brightness> <warmth>`
- `MODE <name> <brightness>` → 切换灯效并回 `LAMP MODE <name> <bri> <warmth>`
- `SET <brightness> <warmth>` → 静态亮度/暖度，回 `LAMP OK` 或 `LAMP ERR`

---

## 6. 上位机语音链路（第三周）

入口：`python -X utf8 -m lamp_host.voice_demo`（或 `打开第三周联调.cmd`）。

1. **输入**：在线 Paraformer 流式识别；`--offline` 文字输入；`--offline-voice` 本地 Paraformer（需自行准备 `host/models/sherpa-onnx-paraformer-zh-small-2024-03-09/`）。
2. **意图分流**：
   - 明确控灯口令 → 本地解析（`voice/lamp.py` + `link/lamp_usb.parse_lamp_command`）→ `DeviceLink.light` / `light_mode`；
   - 询问位置/照射 → 读取 `runs/state.json`（只接受 2.5 秒内的新鲜数据）；
   - 其他对话 → `DashScopeBrain` 工具调用（或离线 `StubBrain`）。
3. **坐标规则**：
   - 标定有效点云（`frame=desk`、`unit=cm`、`valid=true`、`n_points≥30`）可用于查询与照射；
   - 当前主视觉输出的近似坐标（无 schema 字段、`z=0`，或 `mode=approx`）只允许查询，回复明确标注「近似/未深度标定」，照射请求被拒绝。
4. **执行**：`Runtime.execute` 或 `DeviceLink` 下发；坐标运动经 `world.py` 做桌面系→固件系 z 偏移并做边界校验。
5. **播报**：`WindowsSpeaker` 在线模式优先通过百炼 WebSocket 调 CosyVoice v3-flash（龙婉），1.35s 内未完成或失败则退回 Windows 本地中文语音；离线模式固定使用本地语音。
6. **记录**：每轮写入 `host/runs/voice-acceptance.jsonl`，包含文本、回复、工具确认、耗时、语音来源与是否满足定位判据。

---

## 7. 快速开始

### 7.1 上位机

**总启动入口**：双击仓库根的 `启动台灯.cmd`（或 `cd host` 后 `python -X utf8 -m lamp_host.launcher`），菜单可选：

```
1. 启动整套服务（Web 面板 + 大模型 + 视觉 + 语音）   ← 同时起 runtime（--real-brain，:8080，主线语音走百炼流式管线）和 vision.demo（写 runs/state.json）
2. 语音联调（麦克风，20 轮，不运动）
3. 语音联调（麦克风，20 轮，允许机械臂运动）  ← 运行前会要求确认机械臂周围清空
4. 3D 调试台（只读）
5. 3D 调试台（允许动作）
6. 环境自检                                  ← 检查 Python、百炼 key、依赖、串口、主控、端口
```

也可直接开子命令：`python -X utf8 -m lamp_host.launcher full [--no-vision] [--no-voice] [--serial COM10|--wifi] [--offline] [--no-browser]`、
`... voice [--count N] [--enable-motion] [--say 文字] [--serial COM10|--wifi]`、
`... viewer [--allow-motion]`、`... check`。
启动时会自动发现主控：先探测 `settings.yaml` 的 WiFi TCP（发送只读 `ver`），不通再逐个探测串口（区分主控 `LampArm` 与灯板 `LAMP` 应答）。`full` 模式自动开浏览器到面板，Ctrl+C 会把子进程一起停掉。
`runtime.py` 也新增了 `--serial COMx` / `--wifi` 两个参数，可手动指定连接方式。

```bash
cd host
pip install -r requirements.txt

python -m unittest discover -s tests          # 283 条，应全绿
python -m lamp_host.runtime --say "亮一点" --offline --dump
python -X utf8 -m lamp_host.voice_demo --speaker-test
python -X utf8 -m lamp_host.voice_demo --arm-port COM10 --offline --say "把灯开到百分之三十"
```

`--real-brain` 走百炼 `qwen3.7-flash-2026-07-15`；密钥读取顺序：配置 `brain.api_key` → 环境变量 `DASHSCOPE_API_KEY` → 本机 DPAPI 加密密钥 `%LOCALAPPDATA%\S03_VoiceControl\dashscope.key`。没有密钥时自动降级到本地规则。

视觉输出（检测/骨架 + AI 场景快照；深度探针见 `tools/phone_probe.py`）：

```bash
cd host
python -m lamp_host.vision.demo --camera astra --state runs/state.json
python -m lamp_host.vision.demo --ai-state runs/ai_scene.json --ai-every 2.0
python tools/phone_probe.py --target 手机 --color-index astra
```

面板与 3D 调试器：

```bash
python -m lamp_host.runtime                       # Web 面板 + 运行时
python -m tools.arm_viewer --port COM10           # 只读 3D 预览
python -m tools.arm_viewer --port COM10 --allow-motion
```

### 7.2 主控固件

```powershell
cd esp32
pio test -e native                                # 30 条核心逻辑测试
pio run -e esp32dev                               # 编译
.\..\tools\build_firmware.ps1 -Upload -Port COM10 -BuildDir "$env:TEMP\LampArmBuild"
```

仓库路径含中文时需通过 `tools/build_firmware.ps1` 同步到纯英文构建目录再编译/烧录；不要直接编辑脚本生成的构建目录。

### 7.3 灯板固件

```bash
arduino-cli compile --fqbn esp32:esp32:esp32c3:CDCOnBoot=cdc esp32c3/LampSerial
arduino-cli upload -p COM12 --fqbn esp32:esp32:esp32c3:CDCOnBoot=cdc \
  --input-dir <编译输出目录>
```

环境：Arduino-ESP32 `2.0.12`，Adafruit NeoPixel `1.12.0`，`USB CDC On Boot = Enabled`。

---

## 8. 当前状态与限制

| 项目 | 状态 |
|---|---|
| 上位机测试 | 283 条全部通过（无硬件、无 key、无外网） |
| 主控固件 | `pio test -e native` 30/30；`esp32dev` 编译成功 |
| 灯板固件 | Arduino 编译成功（Flash ~20%） |
| 语音链路软件 | 在线识别/本地口令/播报/控灯/查坐标/照射流程已实现并有单测与模拟主控验证 |
| 离线语音识别 | 代码与测试保留，但模型未随仓库提供；放入 `host/models/...` 并安装 `sherpa-onnx` 后可用 |
| 深度视觉 | 深度已接通（OpenNI2，Astra Pro 640×480@30，实测有效点约 88%），`detections[]` 输出 `frame/unit/x/y/z/n_points/valid/reason/mode`；4×4 外参 T 标定、RGB-D 对齐与 runtime 挂载待完成，未标定前 `mode=approx` 仅可查询 |
| 主线语音 | `runtime.py` 已换成与 `voice_demo` 同一套百炼流式管线：Paraformer 实时听写 + CosyVoice v3-flash（超时降级 Windows 本地中文语音），读 `DASHSCOPE_API_KEY` 或 DPAPI 加密的 `dashscope.key`；不再依赖 `voice.appkey`/NLS |
| 灯光回执 | 主控串口 `OK light` 仅表示已发帧，灯板无回执 |
| 真机标定 | L4 默认 17.70 cm 仍为夹爪尖端值；灯罩装好后需 `cfg l4` 实测并重标 |
| 固件烧录 | 新固件需按上节烧录主控与灯板后再做真机验证 |

---

## 9. 文档索引

| 文档 | 内容 |
|---|---|
| [`快速上手.md`](快速上手.md) | 新机器环境安装、最小运行路径 |
| [`host/README.md`](host/README.md) | 上位机分层、模块细节、语音/面板/调试器使用 |
| [`esp32/README.md`](esp32/README.md) | 主控固件引脚、模块、控制流、协议、命令表 |
| [`esp32c3/README.md`](esp32c3/README.md) | 灯板引脚、UART 帧、8 种灯效、USB 调试协议、编译 |
| [`docs/第三周现场联调.md`](docs/第三周现场联调.md) | 接线、固件烧录、语音联调与验收流程 |
| [`docs/S03_工作成果与测试记录.md`](docs/S03_工作成果与测试记录.md) | 语音与大模型实现说明与测试覆盖 |
| [`docs/硬件与接线.md`](docs/硬件与接线.md) | 引脚、供电、舵机、灯板接线、标定 |
| [`docs/坐标系规范.md`](docs/坐标系规范.md) | 桌面系/固件系/相机系、物体 JSON schema、标定要求 |
| [`host/docs/02-接口契约.md`](host/docs/02-接口契约.md) | 设备协议与模块接口契约 |
| [`docs/排障手册.md`](docs/排障手册.md) | 常见故障与排查命令 |
| [`host/tools/arm_viewer/README.md`](host/tools/arm_viewer/README.md) | 3D 调试器使用与只读约定 |
| [`docs/分工与任务.md`](docs/分工与任务.md) | 团队分工、文件边界、验收命令 |
