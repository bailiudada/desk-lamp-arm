# 小灯 · 桌面机械臂台灯

[![CI](https://github.com/bailiudada/desk-lamp-arm/actions/workflows/ci.yml/badge.svg?branch=main)](https://github.com/bailiudada/desk-lamp-arm/actions/workflows/ci.yml)
![项目状态](https://img.shields.io/badge/项目状态-已完结-21865b)
![Python](https://img.shields.io/badge/Python-3.10%2B-3776AB)
![PlatformIO](https://img.shields.io/badge/PlatformIO-ESP32-orange)

**量化工程分析课程项目 · 最终版 · 已完成真机演示验证**

对小灯说「照一下桌上的书」，它会在画面中找到书，转动灯头并调整聚光。把书往旁边挪，灯光会跟着移动。再说「往左照一点」，光斑就会偏向左页，书移动时也会保留这次微调。

[快速上手](快速上手.md) · [手机遥控](host/README.md#手机展示遥控) · [3D 动作编辑](host/tools/arm_viewer/README.md) · [语音与感知](host/docs/云端决策与主动感知.md)

## 最终版能做什么

| 场景 | 操作 | 小灯的反应 |
|---|---|---|
| 定向照明 | 「照一下右边的鼠标」 | 从当前物品中选目标，按本地深度坐标规划姿态并自动聚光 |
| 持续跟踪 | 移动物品，再说「别跟着了」 | 持续更新照射位置，目标被遮挡时暂停更新，收到停止指令后解除跟踪 |
| 光斑微调 | 「往左照一点」「向前挪 5 厘米」 | 调整光斑落点。手机端也能微调，跟踪时可点「居中」清除偏移 |
| 调光与表情 | 「调暖一点」「再聚光一点」「开心一下」 | 控制亮度、色温和聚光，调用内置动作或自定义预设 |
| 主动提醒 | 标定正常坐姿，开启主动感知 | 观察持续倾斜、低头、疑似长时间使用手机和连续在桌前四类状态 |
| 手机展示 | 在同一热点扫码，或输入四位配对码 | 手动触发提醒，或播放动作、灯光、聚光和语音配合的七套表演 |

### 一次完整演示

1. **开场**　手机点「开心开场」。小灯先用暖光眨眼，再用两个开心预设的 13 个落点配合自我介绍，光束随动作收放。
2. **照明**　说「照一下桌上的书」，移动书本，观察跟踪。说「往右一点」，再移动书本，最后说「停止跟踪」。
3. **提醒**　手机点「玩手机提醒」或「坐姿纠正」，可以立即演示播报和动作。手动触发不会写入真实感知记录。
4. **谢幕**　点「晚安谢幕」。小灯挥别、收臂、熄灯。最后在电脑主面板点「停止全部」。

七套表演包括开心开场、生气、害羞、好奇探头、满意鼓励、学习模式和晚安谢幕。编排在 [performances.py](host/lamp_host/panel/performances.py)，五份自定义动作保存在 [host/presets](host/presets/)。

## 启动与调试

**升级到 0–200 亮度**　先检查[灯板供电和接线](docs/硬件与接线.md)第七节，依次更新 ESP32-C3 灯板和 ESP32 主控，再重启上位机。新版主控 `status` 应报告 `bri_max=200`。缺少亮度上限字段的旧主控保持 0–100。灯板不通过 UART 回传固件版本，需要单独确认烧录成功。

双击根目录的 [启动台灯.cmd](启动台灯.cmd)。**5 秒后默认进入全部启动**，只想在电脑上预览时可直接运行 `.\启动台灯.cmd simulate`。切换模式前先点「停止全部」。

| 按键 | 模式 | 用途 |
|---|---|---|
| 1 | 全部启动 | 每次重新做手机 ArUco 标定，再启动深度视觉、云端语音、主动提醒、面板和手机遥控 |
| 2 | 快速调试 | 连接主控，使用手机展示和 3D 编辑，跳过标定、录音和云端决策 |
| 3 | 离线模拟 | 不连真机，查看面板和 3D 预览，编辑预设 |
| 4 | 环境自检 | 检查依赖、设备连接和面板端口 |
| 0 | 退出 | 关闭启动菜单 |

- **首次安装**　按 [快速上手](快速上手.md) 准备 Python 依赖、Astra Pro 深度相机、OpenNI2、YOLO 权重和百炼凭据。公共配置在 `host/config/settings.yaml`，热点配置只覆盖主控地址。
- **手机标定**　在手机上全屏打开 [ArUco 标记](host/tools/calib_marker_4x4_50_id0.png)，核对黑框实际边长和屏幕高度。按配置摆放，绿框稳定后按空格。标定失败或取消时，本次联调不会沿用旧结果。
- **电脑控制**　默认主面板为 `http://127.0.0.1:8080/`，3D 编辑器和手机配对页分别位于 `/viewer/` 和 `/show`。手机请使用配对页生成的局域网地址。只在可信热点使用，避免将二维码和配对码投屏。
- **现场备用**　如果云端服务或相机临时不可用，选择「快速调试」仍可通过手机控制真机、播放预设和固定文案。主控离线时，场景可以播报，但机械臂不会动作。

## 从语音到光斑

```mermaid
flowchart LR
    Mic["电脑麦克风"] --> ASR["流式语音识别"]
    ASR --> AI["云端结构化决策"]
    Camera["Astra Pro"] --> Vision["物品与姿态感知"]
    Vision -->|物品 ID 与提醒事件| AI
    Vision -->|桌面坐标| Plan["本地校验、运动规划与跟踪"]
    AI -->|工具调用| Plan
    AI -->|意图播报| Speaker["电脑扬声器"]
    Plan --> Link["DeviceLink"]
    UI["主面板 / 手机 / 3D 编辑器"] --> Link
    Link --> ESP["ESP32 主控"]
    ESP --> Arm["四轴定位与 ID2 聚光"]
    ESP --> Light["ESP32-C3 圆环灯板"]
    ESP -->|执行回执| Log["面板日志与结果反馈"]
```

**语音决策**　默认使用 Qwen Audio 3.1 Streaming，静音 1500 毫秒分句。电脑可按键说话或持续聆听。云端根据转写、候选物品、可用动作和感知摘要返回 `speech`、`actions` 和 `feedback`。只有通过结构校验的调用才会执行。云端决策失败时不会猜测本地口令。

**运动规划**　模型只选择物品 ID。上位机负责更新坐标、检查可达性和关节限位，必要时在合法范围内寻找近似姿态。遮挡时会区分历史位置与实时观测。光斑是按灯头姿态和参考平面估算的，标定误差和机械间隙都会影响实际落点。

**执行反馈**　意图播报和执行结果分开记录。预设逐落点记录原始目标、规划结果和主控回包。日志默认保存在 `host/runs/logs/`，可能含有转写文本。密钥、运行日志、现场标定和模型权重不随代码发布。

## 项目总结

最初的任务是让机械臂把灯头移到指定位置。实际联调中，物品会被手遮挡，目标点可能超出机械臂的工作范围，语音也可能听错。最后把问题拆成了三步。

- **看得稳**　每轮重新标定。按物品类别短时保留可信位置，等待目标重新出现，减少单帧漏检带来的跳动。
- **照得准**　把灯头姿态、聚光和光斑落点分开控制。跟踪时可以微调，预设也能逐点设置腕部俯仰、灯光和聚光。
- **说得清**　语音先表达意图，执行后再根据回执反馈。电脑、手机和 3D 页面共用一条主控连接，现场可以手动接管或急停。

**最终验收**　完成真机实测。上位机 345 项自动化测试、固件核心 31 项原生测试通过，ESP32 主控固件编译成功。离线浏览器验证覆盖统一启动、重复启动复用、3D 状态更新和停止全部。

复查时，可在 `host/` 运行 `python -X utf8 -m unittest discover -s tests`，在 `esp32/` 运行 `pio test -e native`。姿态与手机使用提醒基于画面估计，演示时请留出机械臂活动空间。

## 工程导航

| 路径 | 作用 |
|---|---|
| `host/lamp_host/launcher.py` | 统一入口、启动顺序和退出 |
| `host/lamp_host/runtime.py` | 设备连接、录音、结构化决策和执行回执 |
| `host/lamp_host/vision/` | 深度感知、姿态和桌面物品状态 |
| `host/lamp_host/panel/` | 电脑控制、手机遥控和展示编排 |
| `host/tools/calib_marker.py` | 手机标记标定 |
| `host/tools/arm_viewer/` | 3D 预览、调试与预设编辑 |
| `host/presets/` | 实际加载的动作 JSON |
| `host/tests/` | 主机、协议与模拟设备回归测试 |
| `esp32/` | PlatformIO 主控固件，负责运动、限位、设备协议和灯板通信 |
| `esp32c3/LampSerial/` | ESP32-C3 灯板固件，负责静态调光和八种灯效 |

<details>
<summary>展开硬件、引脚、协议及编译说明</summary>

## 控制系统组成

### 机械臂主控固件（ESP32）

- **输入**：USB 串口 115200（UART0）与 WiFi TCP 8266 共用同一套协议；支持二进制 0x55 帧与纯文本命令。
- **命令层**：`CommandService` 解析命令，每条命令以 `OK <cmd>` / `ERR <cmd>` 结尾；异步事件以 `EVT <name> ...` 主动上报。
- **应用层**：`LampApp` 组合 `ArmController`（运动）、`LightController`（灯光渐变/场景/闪烁）、`ActionRunner`（关键帧动作）、`BehaviorRules`（模式与联动）、`ConfigStore`（NVS）、`EventReporter`（EVT）。
- **核心库**：`lib/core` 不依赖 Arduino，可在 PC 上运行 Unity 测试。
- **安全与运行行为**：关节硬限位、可达性逆解校验、流式下发按 `tick_ms` 节流；上电默认打开舵机力矩并尝试同步位姿，同步失败后空闲时低频自愈重试；空闲桌宠动作默认关闭。

### 灯板固件（ESP32-C3）

- **硬件**：24 颗 NeoPixel（GPIO3），外接按键（GPIO1）与 BOOT 键（GPIO9），USB CDC 调试串口，UART1（RX=GPIO6 / TX=GPIO7，9600 8N1）接主控。
- 灯板接收主控 UART 定长二进制帧，保留 USB 串口文本命令 `GET`、`LIMITS`、`MODE <name> <brightness>` 和 `SET <bri> <warmth>`。
- **渲染**：静态模式按 `CCT ↔ warmth` 混光；场景模式按 `kModes` 调色板和时间曲线逐帧刷新（25ms 节拍）。

### 上位机

电脑麦克风录音后由云端转成文字。`CloudAgent` 结合当前物品 ID、可用动作和提醒状态生成结构化决策。上位机校验指令、规划照射姿态与聚光，再通过 `DeviceLink` 执行。电脑面板、3D 页面和手机遥控共用设备连接。

## 硬件与引脚

### 主控 ESP32（`esp32/src/BoardConfig.h`）

| 功能 | 引脚/参数 |
|---|---|
| 上位机串口 | UART0 USB，115200；兼容 9600 |
| 总线舵机 | UART1：TX=12，RX=35，EN=14，115200；舵机 ID 2..6 |
| 补光灯 UART | UART2：TX=32，RX=33，9600（接灯板 GPIO6/GPIO7） |
| I2C（备用） | SDA=17，SCL=16 |
| 状态 | LED=26，蜂鸣器=27，按键=36（输入） |
| 网络 | WiFi STA + TCP 8266 + mDNS `lamp.local`；无配置时进入备用 AP 模式 |

### 舵机与运动学

| 关节 | 舵机 ID | 角度或位置范围 | 作用 |
|---|---|---|---|
| 底座 | 6 | −90 ~ 90 | 左右旋转 |
| 肩 | 5 | 0 ~ 180 | 0° 水平前伸，90° 竖直 |
| 肘 | 4 | −90 ~ 90 | 抬臂高度 |
| 腕俯仰 | 3 | −90 ~ 90 | 灯头俯仰 |
| 聚光 | 2 | 总线位置 0–900 | 0 最分散，900 最聚光 |

2 号舵机独立控制灯罩。主面板和 3D 页面可逐格调节，0–900 的行程约为 216°。手机和语音使用 0、400、900 三档。自动跟踪和已有表演沿用 0、400、800，旧预设中的 800 仍按原值执行。

连杆参数（cm）：`L1=2.89`、`L2=10.43`、`L3=8.90`、`L4=17.70`（腕轴到出光口，换灯罩后可通过 `cfg l4` 标定）。`h=12.0 cm` 为桌面到固件坐标原点的竖直距离（`settings.yaml` 的 `world.desk_height_cm`）。

桌面系安全限位（固定）：

| 轴 | 范围 |
|---|---|
| x | 0 ~ 37 cm |
| y | ±37 cm |
| z | 10 ~ 34.2 cm |
| pitch | −77.3 ~ 0° |

### 圆环灯板（ESP32-C3）

- GPIO3 驱动 24 颗 NeoPixel。上位机、主控与灯板直传 0–200 的整数亮度。色温保持 0–100。旧命令、快捷档、预设和表演在范围内沿用原数值，超过 200 的目标会被拒绝。升级后说「亮度调到 100」和「亮度调到百分之五十」都得到 100，说「亮度调到百分之百」得到 200。
- 白光场景调到 200 时，仅灯珠的估算电流约 1.13 A。建议灯板单独使用 5 V、至少 2 A 的稳压电源，另为主控和其他负载留足余量。详见[硬件与接线](docs/硬件与接线.md)第七节。
- 主控接线为 `PA4/GPIO32 → J4 IO6`、`PA5/GPIO33 → J4 IO7`、`GND → GND`。独立供电时与主控共地，断开两板间 5V。灯板 USB 仅用于烧录，禁止与外部 5V 同时接入。
- 主控 `light BRI CCT` → 灯板 `A5 5A 04 01 BRI CCT SUM`；`lightmode NAME BRI` → `A5 5A 04 02 MODE BRI SUM`。

场景灯效（`lightmode`）：

| 名称 | 编号 | 默认亮度（原始值） | 特点 |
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

## 协议速查

### 主控文本命令（串口/TCP 通用，行尾 `\n`）

| 命令 | 作用 |
|---|---|
| `help` / `ver` / `status` | 帮助 / 版本+舵机 / 全局状态 |
| `pose X Y Z PITCH [T]` | 世界坐标运动（固件世界系 cm/度，T 毫秒） |
| `joint B S E W [T]` | 关节角绝对运动（度） |
| `servo 2 POS T` | 上位机聚光位置 0–900，运动时长 200–5000 ms |
| `servo [ID POS [T]]` | 回读全部或单舵机直控（0..1000） |
| `scan [起ID] [止ID]` | 探测总线 |
| `get` / `diag` / `sync` | 位姿 / 自检 / 回读并同步位姿 |
| `home [T]` / `stop` | 回零 / 立即停止 |
| `light BRI CCT` | 静态亮度 0–200，色温 0–100（0 暖 / 100 冷） |
| `lightmode NAME BRI` | 场景亮度 0–200，0 退出并关灯，`breath` 和 `rainbow` 开启时分别固定为 35 和 60 |
| `actions` / `action NAME` | 动作表 / 播放动作（home/nod/shake/look_l/look_r/look_c/alert/greet/sigh/sleep/breathe/near） |
| `mode [NAME]` | 查询/设置模式：manual/idle/follow/alert/talk |
| `event TYPE [X Y Z]` | 投递事件：object/lost/hunch/posture/voice/voiceend |
| `cfg` / `cfg l4 CM` / `cfg trim AXIS DEG` / `cfg save` / `cfg reset` | 标定参数读写 |
| `net` / `wifi SSID PASS` | 网络状态 / 配网 |

应答：`OK <cmd>` 或 `ERR <cmd>`。主动事件：`EVT arm.arrived`、`EVT arm.done`、`EVT arm.synced`、`EVT hunch`、`EVT mode`、`EVT say`、`EVT fault`、`EVT net`。

主控没有灯板回执：`OK light` / `OK lightmode` 表示主控已接受并发出 UART 帧。

### 灯板 UART 帧（主控 → 灯板，9600 8N1）

| 用途 | 7 字节帧 | 校验 |
|---|---|---|
| 静态亮度/色温 | `A5 5A 04 01 BRI CCT SUM` | `SUM = (0x01 + BRI + CCT) & 0xFF` |
| 场景灯效 | `A5 5A 04 02 MODE BRI SUM` | `SUM = (0x02 + MODE + BRI) & 0xFF` |

`BRI` 取 0–200，`CCT` 取 0–100，`MODE` 取 0–7，顺序同场景表。灯板收到合法帧后立即切换，场景模式由灯板自行按时间刷新。

### 灯板固件保留的 USB 文本协议（115200）

`brightness` 为 0–200，`warmth` 为 0–100，与主控色温相反。现场仅在烧录时接入灯板 USB。

- `GET` → `LAMP STATE <brightness> <warmth>`
- `LIMITS` → `LAMP LIMITS 200 100`，只读查询亮度和暖度上限
- `MODE <name> <brightness>` → 切换灯效并回 `LAMP MODE <name> <bri> <warmth>`
- `SET <brightness> <warmth>` → 静态亮度/暖度，回 `LAMP OK` 或 `LAMP ERR`

---

### 先更新 ESP32-C3 灯板

更新亮度范围需要两块板都升级。先点「停止全部」，关闭串口工具，断开主控或外部电源接入灯板的 5V，再接灯板 USB，避免倒灌。请将示例端口 `COM12` 换成灯板实际端口。

```bash
arduino-cli compile --fqbn esp32:esp32:esp32c3:CDCOnBoot=cdc --output-dir out esp32c3/LampSerial
arduino-cli upload -p COM12 --fqbn esp32:esp32:esp32c3:CDCOnBoot=cdc \
  --input-dir out
```

原项目使用 Arduino-ESP32 `2.0.12`。本版在 Arduino-ESP32 `3.3.7-cn`、Adafruit NeoPixel `1.12.0`、`USB CDC On Boot = Enabled` 下编译通过。

### 再更新 ESP32 主控

先拔掉灯板 USB。请将示例端口 `COM10` 换成主控实际端口。从仓库根目录运行以下命令，脚本会同步到纯英文构建目录以兼容中文路径。

```powershell
.\tools\build_firmware.ps1 -Test                                  # 核心逻辑测试
.\tools\build_firmware.ps1 -BuildDir "$env:TEMP\LampArmBuild"    # 仅编译
.\tools\build_firmware.ps1 -Upload -Port COM10 -BuildDir "$env:TEMP\LampArmBuild"
```

脚本会镜像覆盖 `BuildDir`，只使用专用构建目录，不要在其中保存其他文件。

确认两块板烧录完成，恢复灯板独立供电并共地，再重新启动上位机。从低亮度开始，逐步调亮，检查供电压降、接头和灯板温升。

---

</details>

## 文档索引

| 文档 | 内容 |
|---|---|
| [`快速上手.md`](快速上手.md) | 新机器环境安装、最小运行路径 |
| [`host/README.md`](host/README.md) | 上位机分层、模块细节、语音/面板/调试器使用 |
| [`esp32/README.md`](esp32/README.md) | 主控固件引脚、模块、控制流、协议、命令表 |
| [`esp32c3/README.md`](esp32c3/README.md) | 灯板引脚、UART 帧、8 种灯效、USB 调试协议、编译 |
| [`docs/第三周现场联调.md`](docs/第三周现场联调.md) | 历史联调记录 |
| [`docs/S03_工作成果与测试记录.md`](docs/S03_工作成果与测试记录.md) | 历史语音实验记录 |
| [`docs/硬件与接线.md`](docs/硬件与接线.md) | 引脚、供电、舵机、灯板接线、标定 |
| [`docs/坐标系规范.md`](docs/坐标系规范.md) | 桌面系/固件系/相机系、物体 JSON schema、标定要求 |
| [`host/docs/02-接口契约.md`](host/docs/02-接口契约.md) | 设备协议与模块接口契约 |
| [`docs/排障手册.md`](docs/排障手册.md) | 常见故障与排查命令 |
| [`host/tools/arm_viewer/README.md`](host/tools/arm_viewer/README.md) | 3D 调试器使用与只读约定 |
| [`docs/分工与任务.md`](docs/分工与任务.md) | 团队分工、文件边界、验收命令 |
