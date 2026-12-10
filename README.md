# 机械臂台灯 — 软件框架

[![CI](https://github.com/bailiudada/desk-lamp-arm/actions/workflows/ci.yml/badge.svg)](https://github.com/bailiudada/desk-lamp-arm/actions/workflows/ci.yml)

> 桌面台灯形态的五轴机械臂 + 独立网络摄像头 + 语音/自然语言控制 + 驼背识别与灯光联动。
> 本目录是**可交付的完整软件框架**：ESP32 固件工程 + PC 上位机源码 + 运维工具 + 参考材料，
> 每一部分都有独立 README，拿到压缩包即可分工开工。

仓库：<https://github.com/bailiudada/desk-lamp-arm>（公开）　协作规范见 [`docs/Git协作规范.md`](docs/Git协作规范.md)

**新人先看 [`快速上手.md`](快速上手.md)**，10 分钟跑通上位机（不需要硬件）。
知道自己该改哪，看 [`docs/分工与任务.md`](docs/分工与任务.md)。

版本：固件 `v0.4.0`，上位机接口契约 `v0.4`　更新：2026-12-05

- [机械臂 ESP32 主控源码与编译说明](esp32/README.md)
- [ESP32-C3 圆环灯板源码与编译说明](esp32c3/README.md)

---

## 1. 目录结构

```
台灯项目框架/
├── README.md                  ← 本文件：整体架构、完成度、怎么跑
├── 快速上手.md                 ← 新人入口：环境准备、三步跑通、目录导航
├── .gitattributes             换行符统一（源码 LF，Windows 脚本 CRLF）
├── .gitignore                 排除 .pio / __pycache__ / key / zip
├── .github/
│   ├── workflows/ci.yml       推上来就跑单测（host 167 + firmware 28）
│   └── CODEOWNERS             目录归属，PR 自动找对应的人 review
├── .githooks/pre-commit       提交前：扫 key + 跑相关单测
├── esp32/                     ESP32 固件工程（完整 PlatformIO 项目，可直接 pio run）
│   ├── README.md              ← 固件详细文档：引脚、协议、命令表、标定、编译烧录
│   ├── platformio.ini         esp32dev / native 两个环境
│   ├── src/                   main.cpp + app/ comm/ hal/ + BoardConfig.h
│   ├── lib/core/              运动学、关节映射、动作库、行为规则（纯 C++，可在 PC 上跑测试）
│   ├── test/test_core/        28 条单元测试（pio test -e native）
│   ├── scripts/               PlatformIO 构建补丁（补 Network 依赖 CPPPATH）
│   └── tools/serial_cli.py    串口/TCP 命令行调试工具
├── esp32c3/                  S03 圆环灯板 Arduino 工程（LampSerial.ino）
├── host/                      上位机（Python 3.10+）
│   ├── README.md              ← 上位机详细文档：分层、完成度、地址、云端接口、待办
│   ├── docs/02-接口契约.md     ← 四接口契约 + 命令表 + EVT 表，改接口先改这里
│   ├── config/settings.yaml   ← 唯一配置源（地址、阈值、provider 全在这里）
│   ├── lamp_host/
│   │   ├── config/            配置唯一读取处
│   │   ├── video/source.py    单路 RTSP 解码，多消费者
│   │   ├── vision/            检测 + COCO-17 骨架 + 驼背 + 跟踪，demo 输出 JSON
│   │   ├── voice/             audio.py 音频源 / nls.py 云端接口 / pipeline.py 闭环
│   │   ├── link/device_link.py 唯一下行入口 + 断线重连
│   │   ├── brain/             context.py 上下文 / llm.py HTTP 接口 / brain.py 契约
│   │   ├── panel/             S04 Web 调试面板（FastAPI + WebSocket + MJPEG）
│   │   └── runtime.py         组合根
│   ├── tests/                 167 条单测（含视觉 37、面板 38；不需要硬件/key/外网）
│   └── requirements.txt
├── tools/                     运维与调试工具（不参与运行时）
│   ├── README.md              ← 工具索引
│   ├── build_firmware.ps1     同步到英文路径并编译/烧录（中文路径编译必挂，靠它绕）
│   └── camera/                雄迈 XM530：配网、取流验证、参数调试、协议探测
│       ├── README.md          ← 11 个脚本清单 + 地址表 + 踩过的坑
│       ├── web/               抓下来的摄像头前端资源（逆向配置结构用）
│       ├── logs/              现场排查记录（"无线驱动没起"的证据）
│       └── samples/           调锐度前后的画质对比截图
├── docs/                      团队文档
│   ├── Git协作规范.md          ← 分支模型、提交规范、目录归属、每天怎么用
│   ├── 分工与任务.md           ← 谁改哪些文件、验收标准、并行不打架的边界
│   ├── 硬件与接线.md           ← 引脚表、舵机 ID、L4 标定、IP 与网段
│   ├── 排障手册.md             ← 按症状查，全是实际踩过的坑
│   └── 参考材料索引.md         ← 包里有什么、没什么、去哪拿
└── 参考/                      原始资料
    ├── 基础要求.txt            任务书原文
    ├── 迭代计划/               三份 xlsx（含 H01–H05 硬件任务）
    └── python-dvr/            雄迈 DVRIP 协议库 + 3 份官方协议 PDF（摄像头部分的依据）
```

---

## 2. 系统架构

```mermaid
flowchart LR
    CAM["USB 深度摄像头<br/>Orbbec ASTRA PRO<br/>RGB + 结构光深度"]
    MIC["USB 麦克风<br/>（主）"]
    CAMAU["摄像头 PCMA 音轨<br/>（兜底）"]

    subgraph PC["上位机 PC（感知与决策）"]
        direction TB
        VID["video/<br/>单路解码·多消费者"]
        VIS["vision/<br/>检测骨架·驼背判定"]
        AUD["voice/<br/>NLS ASR/TTS·VAD 闭环"]
        CTX["brain/context.py<br/>世界状态·裁剪·回填"]
        BRN["brain/llm.py<br/>qwen-plus 工具调用"]
        LNK["link/<br/>DeviceLink 唯一下行入口"]
        PNL["panel/<br/>Web 调试面板 :8080"]
    end

    subgraph ESP["ESP32（实时与安全）"]
        direction TB
        CMD["CommandService<br/>文本命令 + OK/ERR 哨兵"]
        MOT["ArmController<br/>运动学·限位·到位检测"]
        ACT["ActionRunner<br/>非阻塞关键帧动作"]
        LGT["LightController<br/>渐变·呼吸·闪"]
        EVT["EventReporter<br/>EVT 主动上报"]
    end

    SERVO["5× 总线舵机<br/>ID 2..6 · 115200"]
    LED["调光模块<br/>亮度 / 色温"]

    CAM -->|USB| VID
    MIC --> AUD
    CAMAU --> AUD
    VID --> VIS
    VIS -->|物体/姿态| CTX
    AUD -->|识别文本| CTX
    CTX -->|快照 messages| BRN
    BRN -->|Plan 工具调用| LNK
    LNK -->|执行结果回填| CTX
    VID --> PNL
    LNK --> PNL
    LNK <-->|"TCP 8266 / lamp.local"| CMD
    CMD --> MOT --> SERVO
    CMD --> ACT --> SERVO
    CMD --> LGT --> LED
    MOT -.-> EVT -.->|"EVT 行"| LNK
    ACT -.-> EVT
    LGT -.-> EVT
```

**三条铁律**（设计时定的，别推翻）：

1. **视频绝不经过 ESP32。** 1080p25 约 3~4 Mbps，ESP32 无硬件编码器，转发会拖死运动控制。摄像头和 PC 直连。
2. **固件必须能在没有 PC 的情况下独立活着。** 断连回零、驼背提醒、按键切灯，全在板子上跑。
3. **越界坐标在 `DeviceLink` 层就拒绝。** 不让 LLM 把臂甩出去，安全兜底不放在模型手里。

---

## 3. 当前完成度（诚实版）

先回答问题：**"整条链路打通了吗？"——骨架通了，中间两层还是空壳。**

| 环节 | 状态 | 说明 |
|---|---|---|
| 摄像头 → 上位机（RTSP 拉流） | ✅ 已实现 | 单线程解码、只留最新帧、断线 2s 自动重连、`subscribe()` 多消费者共享 |
| 上位机 → ESP32（TCP 命令） | ✅ 已实现 | 文本行协议，靠 `OK/ERR` 哨兵同步，不用静默超时猜应答 |
| ESP32 → 舵机（运动控制） | ✅ 已实现 | 真三维逆解、限位、梯形规划、非阻塞动作队列、断电重启后可动 |
| ESP32 → 上位机（事件上报） | ✅ 已实现 | `EVT arm.arrived / arm.done / hunch / mode / fault / net`，只在变化时发 |
| 灯光控制 | ✅ 已实现 | 渐变/呼吸/闪烁 + 5 组预设，调光模块协议待实测 |
| 配置与持久化 | ✅ 已实现 | NVS 存 L4 杆长、关节 trim、默认灯态、WiFi 凭据 |
| 视频 → 视觉（看懂画面） | 🟡 代码就绪 | `vision/base.py` 有 `Detector` 协议、`HunchMonitor`、像素→桌面坐标；`vision/yolo.py` + `posture.py` + `track.py` + `engine.py` + `demo.py` 已实现「YOLO11 检测 + COCO-17 骨架 + 驼背 + 稳定 id → 一段 JSON」，PC 摄像头 demo 可跑；深度相机到货后补 3D、归属与跟随 |
| 上下文 + 决策（记住、判断、调工具） | ✅ 可用 | `brain/context.py` 世界状态由 EVT 刷新、按轮裁剪、工具结果回填；`brain/llm.py` **直接打 OpenAI 兼容 HTTP 接口**，含重试/用量/降级。**无 key 未实测** |
| 语音（听懂人话） | ✅ 接口就绪 | `voice/nls.py` 三个真 HTTP 接口（CreateToken 签名 / 一句话识别 / 语音合成）；`voice/pipeline.py` 能量 VAD 断句 → ASR → 决策 → TTS 闭环。**无 key 未实测** |
| 面板 | ✅ S04 已实现 | `panel/`：实时画面 + 检测框/骨架、灯光/位姿/动作控制、集中日志；38 条单测 |

一句话：**"拉流 → 视觉 JSON → 决策 → 下发 → 舵机动 → 事件回传"的管道已逐段可测，面板也已落地；缺的是真实云端 key、深度相机到货后的 3D/归属，以及真机联调。**
`runtime.py` 主循环里留了 `TODO(S02)` 挂载点，S04 面板已经挂上，S02 检测/骨架已实现，只是还没接进主循环。

测试：`python -m unittest discover -s tests` → **167 条全绿**（92 基础 + 38 面板 + 37 视觉），覆盖上下文、云端 HTTP（本地 mock 服务端真实发请求）、
链路协议、断线重连、驼背判定与视觉解析、面板接口与渲染。全部不需要硬件、不需要 key、不需要外网。

固件侧验证情况：`pio run -e esp32dev` 通过（Flash 76.6% / RAM 15.7%），`pio test -e native` 28/28 全绿；
**尚未烧录验证**（烧录时 COM10 被串口助手占用）。烧录后 `ver` 应回 `LampArm fw 0.4.0` + `OK ver`。

---

## 4. 快速开始

### 4.1 固件（ESP32）

> ⚠️ **编译前必须把 `esp32/` 复制到纯英文路径**（例如 `D:\Embedded\lianghua`）。
> 当前目录含中文，xtensa 链接器会报 `cannot open map file`，这不是代码问题。

```bash
cp -r esp32 /d/Embedded/lianghua && cd /d/Embedded/lianghua

pio run -e esp32dev                       # 编译
pio test -e native                        # 28 条核心逻辑单测，不需要板子
pio run -e esp32dev -t upload --upload-port COM10    # 烧录（先关掉串口助手）
pio device monitor -b 115200              # 看日志
```

上电后串口应看到：

```
LampArm fw 0.4.0
[net] STA 玖号公寓 -> 192.168.1.23
[net] mDNS lamp.local:8266
```

首次配网用串口命令（会写进 NVS，之后自动连）：

```
wifi 玖号公寓 <WiFi密码>
cfg save
```

### 4.2 上位机（PC）

```bash
cd host
pip install -r requirements.txt
python -m lamp_host.runtime --no-panel
```

能连上就说明链路通了：会打印设备发来的 `[evt] arm.arrived ...` 之类。

不接硬件、不接云端也能验证认知层（这是目前最完整可测的一段）：

```bash
python -m lamp_host.runtime --say "亮一点" --offline --dump   # 打印喂给模型的消息
python -m unittest discover -s tests -v                       # 167 条单测全绿
```

`--real-brain` 走百炼 `qwen-plus`，需要 `DASHSCOPE_API_KEY`；没有 key 会自动降级到 `StubBrain`，
所以 S03 之前所有人都能用同一份代码联调，不会因为没 key 卡住。

**一轮对话的固定顺序**（写在 `runtime.on_utterance()` 里，别改）：
`note_utterance → snapshot → brain.handle → note_reply → execute → note_action`。
少任何一步，下一轮模型就会失忆，或者不知道上一步到底成没成。

改地址只改 `host/config/settings.yaml`，代码里没有硬编码：

```yaml
device:
  host: 192.168.1.23      # 固件 0.4.0 起也可以写 lamp.local
  port: 8266
camera:
  # 旧网络摄像头已退役；新相机走 USB（UVC RGB + Orbbec 结构光深度），到货后改这里
  uvc_index: 0
  stream_vision: "rtsp://192.168.1.10:554/user=admin&password=&channel=1&stream=1.sdp?"
```

### 4.3 摄像头

现用 **Orbbec ASTRA PRO**（USB 2.0 深度相机：RGB 1280×1024@30，结构光深度 0.6–8m、1m 处 ±3mm、640×480@30），
三脚架固定在桌面外，不装在机械臂上；**安装位置与标定待定**。

- 到货前：已加 `UvcSource`，用 **PC 自带摄像头** 跑 `python -m lamp_host.vision.demo`（检测 + 骨架 + 驼背 + JSON）
- 到货后：RGB 走 UVC，深度走 Orbbec SDK（资料随相机补充），再做 RGB-D 对齐和真实三维坐标
- 旧雄迈 XM530 网络摄像头方案**已退役**，`tools/camera/` 仅作历史存档

---

## 5. 协议速查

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

## 6. 硬件参数

| 项 | 值 |
|---|---|
| 主控 | ESP32-WROOM-32（`esp32dev`） |
| 舵机 | 总线舵机 LX-16A 协议，ID 2..6（夹爪已拆），Serial1 @115200 |
| 杆长 | L1=2.89 L2=10.43 L3=8.90 **L4=17.70 cm（待重测）** |
| 摄像头 | 雄迈 XM530_55X20-WG_8M，RTSP 554，ONVIF 8899 |
| 调光 | 串口 9600，GPIO32/33，协议 `A5 5A 04 01 BRI CCT SUM`（模块到手需 `raw` 试通） |
| 网络 | ESP32 当 STA 连「玖号公寓」，TCP 8266 + mDNS `lamp.local` |

---

## 7. 分工

| 编号 | 负责人 | 内容 | 状态 |
|---|---|---|---|
| S01 | 孙朝源 | 固件控制框架：EVT 上报、OK 哨兵、mDNS、运动学与限位 | ✅ 已完成（待烧录验证） |
| S02 | 李泫铭 | 视觉：YOLO11 检测 + COCO-17 骨架/驼背 + JSON，产出事件 | 进行中 |
| S03 | 李明轩 | 语音：阿里云 ASR/TTS + 百炼 `qwen-plus` 工具调用 | 待开工 |
| S04 | 杨瑞 | 上位机 Web 调试面板（FastAPI + WebSocket + MJPEG） | ✅ 已完成 |
| H01–H05 | 李泫铭 / 孙朝源 / 李明轩 / 陶吴辰 | 结构件、灯罩、L4 标定、接线与整机装配 | 进行中 |

**每个人具体改哪些文件、验收标准、并行边界 → [`docs/分工与任务.md`](docs/分工与任务.md)**
硬件任务的完整描述在 `参考/迭代计划/第二周量化工程分析I项目迭代计划.xlsx`。

---

## 8. 已知问题（踩过的坑，别重踩）

1. **中文路径编译必挂** —— `cannot open map file`，复制到英文路径再编。
2. **摄像头无线起不来** —— 607 个运行时对象全缺、射频扫不到、断电重启 8 轮无热点。ONVIF 写 WiFi 报 `Action Not Implemented`，DVRIP 写 `NetWork.Wifi` 回 `Ret:100` 但回读不变。已放弃，走网线。
3. **ESP32 不能开热点** —— PC 只有一个无线网卡，连热点就断外网，阿里云 ASR/LLM/TTS 全废。AP 只做离线兜底。
4. **L4 还是夹爪尖端的 17.70** —— 灯罩装好后必须重测并 `cfg l4` + `cfg save`，否则逆解给出"数学成立、机械够不着"的解。
5. **断电重启不能动** —— 已修：`ArmController` 不再假设上电位姿等于 home，用 `pose_known_` 强制下发绝对位置。
6. **驼背提醒首次不触发** —— 已修：冷却计时改由 `alerted_once_` 驱动。
7. **`arm.done` 被打断误报** —— 已修：`ActionRunner::doneCount()` 区分自然播完，打断改发 `EVT fault action X ABORTED`。
8. **调光模块协议未验证** —— 现在按推测的 `A5 5A 04 01 BRI CCT SUM` 写，模块到手先用 `raw` 命令试通再改 `LightDriver`。
9. **OSD 水印关不掉** —— 该型号没有对应 ONVIF 接口，只能后期在画面上裁剪或忽略。

---

## 9. 还缺什么（诚实清单）

按"卡不卡演示"排序，不是按工作量。

### 卡演示的（必须做）

| # | 缺什么 | 归谁 | 说明 |
|---|---|---|---|
| 1 | **视觉还没真机验证** | S02 | `vision/` 已实现检测 + 骨架 + 驼背 + 跟踪与 JSON，PC 摄像头 demo 可跑；深度相机到货后才补 3D/归属/跟随，`runtime.py` 尚未接引擎 |
| 2 | **所有云端 key 未实测** | S03 / 全组 | LLM、ASR、TTS 的代码是照官方文档写的，请求格式已用 mock 服务端验证，但**没有真 key 跑通过**。填 key 后第一件事是各跑一次 |
| 3 | **固件未烧录验证** | S01 | 编译通过、单测 28/28，但 COM10 被串口助手占用，没实际烧过。烧完先敲 `ver` 看有没有 `OK ver` |
| 4 | **L4 未重测** | H05 | 现在还是夹爪尖端的 17.70cm。灯罩装好后必须重测 + `cfg l4` + `cfg save`，否则逆解给出"数学成立、机械够不着"的解 |
| 5 | **调光模块协议未验证** | S01 | 按推测的 `A5 5A 04 01 BRI CCT SUM` 写的，模块到手先用 `raw` 命令试通 |
| 6 | **面板待真机联调** | S04 | 代码/单测已完成；真实 RTSP、真实 ESP32、S02 检测框/骨架待现场验证 |

### 不卡演示，但迟早要补

| # | 缺什么 | 说明 |
|---|---|---|
| 7 | **没有统一日志** | 现在全是 `print`。现场排障要靠滚动窗口看，建议上 `logging` + 文件轮转，至少把 `EVT` 和命令应答落盘 |
| 8 | **没有开机自启** | 演示时要手动 `python -m lamp_host.runtime`。可以加一个 `run.ps1` 或 Windows 计划任务 |
| 9 | **`video/` 没有单测** | 需要真实摄像头或一段录像才能测，目前靠人工 `probe_rtsp.py` 验证 |
| 10 | **依赖没锁版本** | `requirements.txt` 只写了 `>=`。答辩机器上装出不同版本会很难查，建议 `pip freeze > requirements.lock` |
| 11 | **`safety.max_speed_deg_s` 配了没用** | 上位机不限制速度，靠固件的梯形规划。要么删掉这个配置项，要么在 `pose()` 里按距离算 `ms` |
| 12 | **摄像头 OSD 水印** | 关不掉，只能裁画面或忽略 |

### 已经补上的（这轮）

- 大模型**真 HTTP 接口**（原先是 SDK 包一层，没装包就跑不了）
- 语音**三个真 HTTP 接口**：Token 签名、一句话识别、语音合成（原先只有音频源，没有云端）
- 语音**闭环**：VAD 断句 → 识别 → 决策 → 合成播放
- **断线重连**：`settings.yaml` 早就写了 `reconnect_backoff`，代码里其实没实现，现已补上（指数退避 + 半开连接补发一次）
- **`status` 全字段解析**：原先只解析了 `mode`，现在 `arm/pose_known/alert_count/action/light/net/L4` 全有
- **驼背判定**：角度 + 持续 + 冷却的完整状态机，带单测
