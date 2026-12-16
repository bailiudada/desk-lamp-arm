# 机械臂台灯 · Desk Lamp Arm

[![CI](https://github.com/bailiudada/desk-lamp-arm/actions/workflows/ci.yml/badge.svg)](https://github.com/bailiudada/desk-lamp-arm/actions/workflows/ci.yml)
![Python](https://img.shields.io/badge/Python-3.10%2B-3776AB)
![PlatformIO](https://img.shields.io/badge/PlatformIO-ESP32-orange)

> 一盏**会自己转头的台灯**：桌面台灯形态的五轴机械臂，加上一台独立摄像头、语音交互与视觉理解。
> 你说"把灯照向我的笔记本"，它听懂、看准、转过去；你低头太久，它自己抬起来提醒你。

仓库：<https://github.com/bailiudada/desk-lamp-arm>（公开）　协作规范：[`docs/Git协作规范.md`](docs/Git协作规范.md)

---

## 1. 项目概况

### 1.1 这是什么

一个**把台灯做成机械臂**的作品。整机由三部分组成，各管一段，互不越界：

| 部分 | 是什么 | 管什么 |
|---|---|---|
| **机械本体** | 五轴总线舵机机械臂（原六轴，夹爪已拆）+ 3D 打印灯罩 | 转、俯仰、腕部自转，末端出光 |
| **双固件** | ESP32 主机（运动控制）+ ESP32-C3 灯板（24 颗 NeoPixel） | **实时与安全**：逆解、限位、渐变、断连回零 |
| **上位机** | PC 上的 Python 运行时 | **感知与决策**：视频、视觉、语音、大模型、调试面板 |

它不是一个"语音音箱加个灯"，也不是"机械臂摆着看"。核心追求是**闭环**：看见 → 理解 → 决策 → 动作 → 反馈，
并且这个闭环要在断电重启、网络断掉、云端不可用之后仍然能活下来。

### 1.2 三个核心能力

**① 听懂人话，直接动手**
不是关键词匹配，是让 `qwen-plus` 做工具调用：一句话进上下文层，模型输出结构化 Plan（`arm.point_at` / `light.set` /
`arm.action` / `vision.find`），由 `DeviceLink` 校验越界后下发。回答是口语化的，因为配置里写了人格，不是模板拼接。

**② 看得懂桌面**
YOLO11n 检测桌面物品（杯子、笔记本、键盘……COCO 类名已翻中文）+ YOLO11n-pose 出 COCO-17 骨架。
两路合成一帧 JSON：每个物品带框、中心点、稳定 `id`、桌面坐标；人带十七个关键点和「髋→肩前倾角」。
驼背不是一帧就报警，是**角度 + 持续 3 秒 + 30 秒冷却**的状态机，髋部不可见就返回 `None` 而不是误报。

**③ 断了也能活**
这是设计底线，不是兜底口号。PC 拔掉、路由炸了、云端欠费，机械臂仍然：保持最后位姿、按键切灯、
本地驼背规则照常提醒、超时自动回零。**固件不依赖 PC 才能算通过验收。**

### 1.3 能演示成什么样（目标场景）

| 场景 | 链路 |
|---|---|
| 语音调灯 | "亮一点，暖一些" → VAD 断句 → ASR → LLM → `light.set 70 40` → 渐变执行 → TTS 回一句 |
| 语音指物 | "照一下我的杯子" → `vision.find` 查上下文里的物品表 → 命中坐标 → `arm.point_at` → `EVT arm.arrived` |
| 驼背提醒 | 骨架前倾 >25° 持续 3s → 本地判定 → `EVT hunch` → 灯头抬起 + 红色警示 → 上位机念一句提醒 |
| 面板调试 | 浏览器看实时画面 + 检测框 + 骨架 + 灯光/位姿状态，滑杆改参数即时下发 |

### 1.4 技术栈

| 层 | 选型 |
|---|---|
| 运动控制 | ESP32-WROOM-32 / PlatformIO / C++（运动学库纯 C++，可在 PC 上 `pio test -e native`） |
| 灯板 | ESP32-C3 / Arduino / Adafruit NeoPixel 1.12.0 |
| 视觉 | Python / Ultralytics YOLO11n + YOLO11n-pose / OpenCV |
| 语音 | 阿里云智能语音交互（NLS ASR/TTS）为主，百炼 Paraformer（本地密钥）备选 |
| 决策 | 阿里百炼 DashScope `qwen-plus`（OpenAI 兼容 HTTP，不依赖 SDK） |
| 上位机 | Python 3.10+ / FastAPI + WebSocket + MJPEG |
| 通信 | 文本行协议 over TCP 8266（`OK/ERR` 哨兵 + `EVT` 主动上报）/ USB 串口 |

### 1.5 现在的状态（2026-12-10，第二周收尾）

**第二周 5 项任务 4 项完成，唯一缺口是视觉的位置输出。**

> 模块级都通了，**接缝还没验过**。`runtime.py` 主循环里视觉仍是 `TODO(S02)` 挂载点，
> 也就是说"语音 → 决策 → 动作"这条链已经能跑，"视觉 → 决策"还在用 demo 进程单独验证。
> 下一阶段的核心不是加功能，是**把五个模块串成一条竖线跑一次，并留下证据（录屏 + 日志）**。

测试基线：`python -m unittest discover -s tests` → **234 条全绿**（含 38 条面板 + 37 条视觉 + 23 条 3D 调试器 + 语音播报/离线口令链路），
全部不需要硬件、不需要 key、不需要外网。固件 `pio test -e native` → **28/28**。

### 1.6 团队

| 成员 | GitHub | 负责 |
|---|---|---|
| 孙朝源 | `bailiudada` | `esp32/` 固件、上位机骨架、仓库维护 |
| 李泫铭 | `Ashy-stars` | `host/lamp_host/vision/` 视觉 |
| 李明轩 | `bayleighp248` | `host/lamp_host/voice/`、`brain/`、ESP32-C3 灯板 |
| 杨瑞 | `Jamjamljy` | `host/lamp_host/panel/` 面板 |
| 陶吴辰 | `colintao` | 结构件、装配、`docs/硬件与接线.md` |

新人从 [`快速上手.md`](快速上手.md) 开始，10 分钟跑通上位机（不需要硬件）。
想确认自己该改哪，看 [`docs/分工与任务.md`](docs/分工与任务.md)。

---

## 2. 目录结构

```
台灯项目框架/
├── README.md                  ← 本文件：项目概况、架构、完成度、快速开始
├── 快速上手.md                 ← 新人入口：环境准备、三步跑通、目录导航
├── 打开联合测试.cmd             ← S03 USB 联合控制台一键启动（Windows）
├── .github/
│   ├── workflows/ci.yml       推上来就跑：上位机 167 + 面板 + 固件 28
│   └── CODEOWNERS             目录归属，PR 自动找对应的人 review
├── esp32/                     机械臂主控固件（完整 PlatformIO 工程）
│   ├── README.md              ← 引脚、协议、命令表、标定、编译烧录
│   ├── src/                   main.cpp + app/ comm/ hal/ + BoardConfig.h
│   ├── lib/core/              运动学、关节映射、动作库、行为规则（纯 C++，可 PC 跑测）
│   ├── test/test_core/        28 条单元测试
│   └── tools/serial_cli.py    串口/TCP 命令行调试工具
├── esp32c3/                   圆环灯板固件（Arduino，LampSerial.ino）
├── host/                      上位机（Python 3.10+）
│   ├── README.md              ← 分层、完成度、地址、云端接口、S03 演示说明
│   ├── docs/02-接口契约.md     ← 四接口契约 + 命令表 + EVT 表，改接口先改这里
│   ├── config/settings.yaml   ← 唯一配置源（地址、阈值、provider 全在这里）
│   ├── lamp_host/
│   │   ├── video/source.py    UVC 采集 / RTSP 回退，单路解码多消费者
│   │   ├── vision/            检测 + COCO-17 骨架 + 驼背 + 跟踪 → 一帧 JSON
│   │   ├── voice/             audio 音频源 / nls 云端接口 / paraformer / pipeline 闭环
│   │   ├── brain/             context 上下文 / llm HTTP / brain 工具契约
│   │   ├── link/              DeviceLink 唯一下行入口 + USB 灯板/机械臂演示通道
│   │   ├── panel/             S04 Web 面板（app.py）+ S03 USB 联合控制台（__main__.py）
│   │   └── runtime.py         组合根：一条命令拉起全部
│   ├── vision_demo.py         视觉 demo 入口（VS Code 右键即可跑）
│   ├── vision_brain_demo.py   视觉 JSON → qwen-plus → 动作，回传 PC
│   └── tests/                 234 条单测
├── tools/                     运维与调试工具（不参与运行时）
│   ├── build_firmware.ps1     同步到英文路径再编译（中文路径编译必挂，靠它绕）
│   └── camera/                雄迈 XM530 历史存档：配网、取流、协议探测
├── docs/                      团队文档
│   ├── 坐标系规范.md           **坐标口径唯一出处**：三个坐标系、4×4 外参、物体 schema、标定 SOP
│   ├── Git协作规范.md          分支模型、提交规范、目录归属
│   ├── 分工与任务.md           谁改哪些文件、验收标准、并行不打架的边界
│   ├── 硬件与接线.md           引脚表、舵机 ID、L4 标定、IP 与网段
│   ├── 排障手册.md             按症状查，全是实际踩过的坑
│   ├── S03_工作成果与测试记录.md
│   └── 参考材料索引.md
└── 参考/                      原始资料
    ├── 基础要求.txt            任务书原文
    ├── 迭代计划/               三份 xlsx（含 H01–H05 硬件任务）
    └── python-dvr/            雄迈 DVRIP 协议库 + 官方协议 PDF（摄像头部分的历史依据）
```

---

## 3. 系统架构

```mermaid
flowchart LR
    CAM["USB 摄像头<br/>Orbbec ASTRA PRO / PC 自带"]
    MIC["USB 麦克风<br/>（主）"]

    subgraph PC["上位机 PC · 感知与决策"]
        direction TB
        VID["video/<br/>单路解码·多消费者"]
        VIS["vision/<br/>检测·骨架·驼背·跟踪"]
        AUD["voice/<br/>VAD · ASR · TTS"]
        CTX["brain/context<br/>世界状态·裁剪·回填"]
        BRN["brain/llm<br/>qwen-plus 工具调用"]
        LNK["link/DeviceLink<br/>唯一下行入口·越界拒绝"]
        PNL["panel/<br/>Web 面板 :8080"]
        RT["runtime.py<br/>组合根"]
    end

    subgraph ESP["ESP32 主机 · 实时与安全"]
        direction TB
        CMD["CommandService<br/>文本命令 + OK/ERR"]
        MOT["ArmController<br/>逆解·限位·到位"]
        ACT["ActionRunner<br/>非阻塞关键帧"]
        LGT["LightController<br/>渐变·呼吸·闪"]
        EVT["EventReporter<br/>EVT 上报"]
    end

    subgraph C3["ESP32-C3 · 灯板"]
        NP["24× NeoPixel<br/>8 种灯效"]
    end

    SERVO["5× 总线舵机<br/>ID 2..6 · 115200"]

    CAM -->|USB| VID
    MIC --> AUD
    VID --> VIS
    VIS -->|物体/姿态 JSON| CTX
    AUD -->|识别文本| CTX
    CTX -->|快照 messages| BRN
    BRN -->|Plan 工具调用| LNK
    LNK -->|执行结果回填| CTX
    VID --> PNL
    LNK --> PNL
    LNK <-->|"TCP 8266 / lamp.local"| CMD
    CMD --> MOT --> SERVO
    CMD --> ACT --> SERVO
    CMD --> LGT
    MOT -.-> EVT -.->|"EVT 行"| LNK
    ACT -.-> EVT
    LGT -.-> EVT
    LNK <-->|"USB 串口 115200"| NP
    RT --- VID
```

**五条铁律**（设计时定下的，别推翻）：

1. **视频绝不经过 ESP32。** 1080p25 约 3~4 Mbps，ESP32 无硬件编码器，转发会拖死运动控制。相机和 PC 直连。
2. **固件必须能在没有 PC 的情况下独立活着。** 断连回零、驼背提醒、按键切灯，全在板子上跑。
3. **越界坐标在 `DeviceLink` 层就拒绝。** 不让 LLM 把臂甩出去，安全兜底不放在模型手里。
4. **视觉与面板共享同一路解码。** 不做两次拉流，`VideoSource.subscribe()` 多消费者读同一帧。
5. **一轮对话顺序固定**：`note_utterance → snapshot → brain.handle → note_reply → execute → note_action`。
   少任何一步，下一轮模型就会失忆，或者不知道上一步到底成没成。

---

## 4. 当前完成度（诚实版）

先回答问题：**"整条链路打通了吗？"——骨架通了，接缝没验。**

| 环节 | 状态 | 说明 |
|---|---|---|
| 相机 → 上位机 | ✅ 已实现 | UVC 采集（PC 摄像头即刻可用）；RTSP 保留作回退；断线 2s 自动重连 |
| 上位机 → ESP32 | ✅ 已实现 | 文本行协议，`OK/ERR` 哨兵同步，不用静默超时猜应答；指数退避重连 + 半开补发 |
| ESP32 → 舵机 | ✅ 已实现 | 真三维逆解、限位、梯形规划、非阻塞动作队列、断电重启后可动 |
| ESP32 → 上位机 | ✅ 已实现 | `EVT arm.arrived / arm.done / hunch / mode / fault / net`，只在变化时发 |
| 灯光（主机侧） | ✅ 已实现 | 渐变/呼吸/闪烁 + 5 组预设；**调光模块串口协议待实测** |
| 灯光（C3 灯板） | ✅ 已实现 | 24 颗 NeoPixel，8 种灯效，USB 串口 115200，`SET/MODE` 文本口令 |
| 配置与持久化 | ✅ 已实现 | NVS 存 L4 杆长、关节 trim、默认灯态、WiFi 凭据 |
| 视频 → 视觉 | 🟡 **可用但未接线** | 检测 + 骨架 + 驼背 + 跟踪 + 一帧 JSON 已完成，37 条单测；靠 `vision_demo.py` 独立进程跑，**`runtime.py` 主循环尚未挂载**；`pixel_to_desk` 为线性近似，桌面未标定 |
| 上下文 + 决策 | ✅ 可用 | 世界状态由 EVT 刷新、按轮裁剪、工具结果回填；`llm.py` 直接打 OpenAI 兼容 HTTP（含重试/用量/降级） |
| 语音 | ✅ 已合主线 | NLS 三接口（Token 签名/一句话识别/合成）+ 能量 VAD 断句 → ASR → 决策 → TTS 闭环；**真 key 未实测** |
| Web 面板 | ✅ 已合主线 | 实时画面 + 检测框/骨架叠加、灯光/位姿/动作控制、集中日志；会话 token + Host/Origin 校验 + CSP，默认只绑 `127.0.0.1` |

**两套面板并存，注意别搞混**：

| 入口 | 代码 | 用途 |
|---|---|---|
| `python -m lamp_host.panel` 或 `打开联合测试.cmd` | `panel/__main__.py` | S03 **USB 联合控制台**：桌面浏览器按钮控灯板 + 机械臂，用于串口联调 |
| `python -m lamp_host.runtime`（默认启用） | `panel/app.py` | S04 **Web 调试面板** `127.0.0.1:8080`：接真实运行时，看画面/状态/日志 |

最终对外只讲一套（建议留 S04），另一套降级为"无 PC 时的兜底"——这个决定还没拍。

### 固件侧验证情况

`pio run -e esp32dev` 通过（Flash 76.6% / RAM 15.7%），`pio test -e native` 28/28。
**真机烧录验证仍待补**，烧完第一件事是敲 `ver`，应回 `LampArm fw 0.4.0` + `OK ver`。

---

## 5. 快速开始

### 5.1 上位机（PC，不需要硬件）

```bash
cd host
pip install -r requirements.txt

python -m unittest discover -s tests        # 234 条，应全绿
python -m lamp_host.runtime --say "亮一点" --offline --dump
```

`--dump` 会打印真正要发给大模型的消息：人格 + 硬规则 + 世界状态 + 刚才做了什么 + 裁剪后的历史。
多跑几句能看到"刚才做了什么"在累积——这就是上下文层在工作。

`--real-brain` 走百炼 `qwen-plus`，需要 `DASHSCOPE_API_KEY`；没 key 自动降级到本地规则，
所以没申请到 key 的人也能用同一份代码联调，不会被卡住。

### 5.2 视觉（不用命令行，VS Code 里右键即可）

```bash
python vision_demo.py            # 实时画面：检测框 + 骨架 + 每秒打印 JSON
python vision_brain_demo.py      # 视觉 JSON → qwen-plus → 动作，回传 PC
```

### 5.3 固件（ESP32 主机）

> ⚠️ **编译前必须放到纯英文路径**（例如 `D:\Embedded\lianghua`）。
> 当前目录含中文，xtensa 链接器会报 `cannot open map file`，这不是代码问题。
> 用 `tools/build_firmware.ps1` 会自动 robocopy 过去再编——**别直接改那个目录，会被覆盖**。

```bash
pio run -e esp32dev                                   # 编译
pio test -e native                                    # 28 条核心逻辑单测，不需要板子
pio run -e esp32dev -t upload --upload-port COM10     # 烧录（先关串口助手）
pio device monitor -b 115200
```

上电后串口应看到：

```
LampArm fw 0.4.0
[net] STA 玖号公寓 -> 192.168.1.23
[net] mDNS lamp.local:8266
```

首次配网用串口命令（写进 NVS，之后自动连）：`wifi 玖号公寓 <密码>` → `cfg save`

### 5.4 灯板（ESP32-C3）

Arduino IDE 选 `ESP32C3 Dev Module`，`USB CDC On Boot = Enabled`，打开 `esp32c3/LampSerial/LampSerial.ino` 验证上传。
依赖 Arduino-ESP32 `2.0.12` + Adafruit NeoPixel `1.12.0`。

### 5.5 摄像头

现用 **Orbbec ASTRA PRO**（USB 2.0 深度相机：RGB 1280×1024@30，结构光深度 0.6–8m，1m 处 ±3mm），
三脚架固定在桌面外侧，**不装在机械臂上**；安装位置与标定待定。

- 到货前：`UvcSource` 已实现，用 **PC 自带摄像头**就能跑视觉 demo
- 到货后：RGB 走 UVC，深度走 Orbbec SDK，再做 RGB-D 对齐和真实三维坐标
- 旧雄迈 XM530 网络摄像头**已退役**，`tools/camera/` 与 `参考/python-dvr/` 仅作历史存档

改地址只改 `host/config/settings.yaml`，代码里没有硬编码：

```yaml
device:
  host: 192.168.1.23      # 固件 0.4.0 起也可以写 lamp.local
  port: 8266
camera:
  uvc_index: 0            # 深度相机到货后在这里加 depth 段
panel:
  host: 127.0.0.1         # 要局域网访问改 0.0.0.0，但必须带启动时的 token
  port: 8080
```

---

## 6. 协议速查

**下行（PC → ESP32）** 一行一条，UTF-8，`\n` 结尾：

| 命令 | 作用 |
|---|---|
| `pose x y z pitch [ms]` | 逆解到笛卡尔位姿（cm / 度） |
| `joint b s e w [ms]` | 直接给四个关节角 |
| `roll deg [ms]` | 腕部自转 |
| `action <名字>` | 播预设动作（`nod` `wave` `point` 等 12 个） |
| `light bri cct` | 亮度 / 色温 0–100 |
| `mode manual\|idle\|follow\|alert\|talk` | 切行为模式 |
| `event object\|lost\|hunch\|posture\|voice\|voiceend x y z` | 视觉/语音侧投递事件 |
| `status` / `stop` / `sync` / `home` | 状态 / 急停 / 同步 / 回零 |
| `cfg l4 <cm>` `cfg save` | 标定 L4 杆长并写 NVS |

**上行（ESP32 → PC）**：每条命令末尾必回一行哨兵 `OK <cmd>` 或 `ERR <cmd>`；
异步事件是 `EVT <name> [args...]`，只在状态变化时发，不刷屏。

```
pose 15 0 10 -40 1500
OK pose
EVT arm.arrived 15.0 0.0 10.0 -40.0
EVT arm.done nod
```

完整命令表、事件表、四接口契约见 [`host/docs/02-接口契约.md`](host/docs/02-接口契约.md)。

---

## 7. 硬件参数

| 项 | 值 |
|---|---|
| 主控 | ESP32-WROOM-32（`esp32dev`），WiFi STA 连「玖号公寓」，TCP 8266 + mDNS `lamp.local` |
| 舵机 | 总线舵机 LX-16A 协议，ID 2..6（夹爪已拆），Serial1 @115200 |
| 杆长 | L1=2.89 L2=10.43 L3=8.90 **L4=17.70 cm（夹爪尖端值，灯罩装好后必须重测）** |
| 相机 | Orbbec ASTRA PRO（USB UVC RGB + 结构光深度）；旧雄迈 XM530 已退役 |
| 灯板 | ESP32-C3 + 24 颗 NeoPixel（GPIO3），USB 串口 115200 |
| 调光模块 | 串口 9600，GPIO32/33，协议 `A5 5A 04 01 BRI CCT SUM`（待实测） |
| 麦克风 | PC 的 USB 麦为主；摄像头 PCMA 音轨作兜底（只改 `settings.yaml`） |

---

## 8. 分工

| 编号 | 负责人 | 内容 | 状态 |
|---|---|---|---|
| S01 | 孙朝源 | 固件框架：EVT 上报、OK 哨兵、mDNS、运动学与限位；上位机组合根 | ✅ 已完成 v0.4.0（真机烧录待验） |
| S02 | 李泫铭 | 视觉：YOLO11 检测 + COCO-17 骨架/驼背 + 跟踪 → JSON | 🟡 基本链路跑通；**物品位置未闭环，桌面未标定** |
| S03 | 李明轩 | 语音（NLS ASR/TTS + Paraformer）+ 百炼 `qwen-plus` 工具调用 + C3 灯板 | ✅ 已合主线（真 key 待实测） |
| S04 | 杨瑞 | 上位机 Web 调试面板（FastAPI + WebSocket + MJPEG + 鉴权） | ✅ 已合主线（真机联调待做） |
| H01–H05 | 李泫铭 / 孙朝源 / 李明轩 / 陶吴辰 | 结构件、灯罩装配、L4 标定、走线与整机收尾 | ✅ H05 灯罩已装（L4 待重测） |

每人具体改哪些文件、验收标准、并行边界 → [`docs/分工与任务.md`](docs/分工与任务.md)。
第二周迭代计划与完成情况 → `参考/迭代计划/第二周量化工程分析I项目迭代计划 总结.xlsx`。

---

## 9. 已知问题（踩过的坑，别重踩）

1. **中文路径编译必挂** —— `cannot open map file`，复制到英文路径再编（用 `tools/build_firmware.ps1`）。
2. **摄像头无线起不来** —— 607 个运行时对象全缺、射频扫不到、断电重启 8 轮无热点。ONVIF 写 WiFi 报
   `Action Not Implemented`，DVRIP 写 `NetWork.Wifi` 回 `Ret:100` 但回读不变。已放弃，那台已退役。
3. **ESP32 不能开热点** —— PC 只有一个无线网卡，连热点就断外网，阿里云 ASR/LLM/TTS 全废。AP 只做离线兜底。
4. **L4 还是夹爪尖端的 17.70** —— 灯罩现已装好，**这个数必须重测**，否则逆解给出"数学成立、机械够不着"的解。
5. **断电重启不能动** —— 已修：`ArmController` 不再假设上电位姿等于 home，用 `pose_known_` 强制下发绝对位置。
6. **驼背提醒首次不触发** —— 已修：冷却计时改由 `alerted_once_` 驱动。
7. **`arm.done` 被打断误报** —— 已修：`ActionRunner::doneCount()` 区分自然播完，打断改发 `EVT fault action X ABORTED`。
8. **调光模块协议未验证** —— 现在按推测的 `A5 5A 04 01 BRI CCT SUM` 写，模块到手先用 `raw` 试通再改 `LightDriver`。
9. **公开仓库曾泄露摄像头密码** —— 已改环境变量 `DVR_HOST/DVR_USER/DVR_PASSWORD`，提交前有 pre-commit 扫 key。
10. **`.venv` 里跑 demo 会串环境** —— 用 `打开联合测试.cmd`（内部 `-E -s` 隔离），别手敲 `python` 猜解释器。

---

## 10. 还缺什么（按"卡不卡演示"排序）

### 卡演示，必须做

| # | 缺什么 | 归谁 | 说明 |
|---|---|---|---|
| 1 | **L4 重测** | 陶吴辰 + 孙朝源 | 灯罩已装完，`cfg l4 <实测>` + `cfg save`，再补九点标定。十分钟的事，但它是逆解地基 |
| 2 | **桌面四点单应标定** | 李泫铭 + 孙朝源 | 现在 `desk_span_cm: 40` + `pixel_to_desk` 线性近似，坐标不可信，指物必偏 |
| 3 | **端到端联调** | 孙朝源主，四人配合 | 语音 → LLM → 视觉 → 动作 串一条竖线，实测 ≤3s，留录屏 + log |
| 4 | **视觉接进主循环** | 李泫铭 | `runtime.py` 的 `TODO(S02)` 还在，视觉目前只能独立进程跑 |
| 5 | **视觉真机验证** | 李泫铭 | `YoloDetector` 零测试覆盖，真实推理还没人见过带框的图。要一张截图 + 一份物品标定表 |
| 6 | **云端 key 实测** | 李明轩 / 全组 | LLM / ASR / TTS 请求格式已用 mock 服务端验证，但没真 key 跑通过 |
| 7 | **固件真机烧录** | 孙朝源 | 编译过、28/28，但没实际烧过。烧完先敲 `ver` |
| 8 | **调光模块协议** | 孙朝源 | 用 `raw` 试通再改 `LightDriver` |

### 不卡演示，但迟早要补

| # | 缺什么 | 说明 |
|---|---|---|
| 9 | **两套面板收敛成一套** | S03 控制台 vs S04 Web 面板，答辩只讲一套 |
| 10 | **没有统一日志** | 现在全是 `print`。建议上 `logging` + 文件轮转，至少把 `EVT` 与命令应答落盘 |
| 11 | **没有开机自启** | 演示要手动起进程，加 `run.ps1` 或计划任务 |
| 12 | **`video/` 没有单测** | 需要真实相机或录像，目前靠人工验证 |
| 13 | **依赖没锁版本** | `requirements.txt` 只有 `>=`，答辩机装出不同版本很难查，建议 `pip freeze` 一份 lock |
| 14 | **`safety.max_speed_deg_s` 配了没用** | 上位机不限制速度，靠固件梯形规划。要么删配置，要么在 `pose()` 里按距离算 `ms` |
| 15 | **Paraformer 密钥本机绑定** | DPAPI 加密，只有李明轩机器能解，换机需重新录入 |
