# lamp-host — 机械臂台灯上位机

PC 侧运行时。ESP32 固件工程与本目录同级（交付包里叫 `esp32/`，工作副本里是 `firmware/`，指向 `D:\Embedded\lianghua` 的目录联接）。

**接口契约见 [`docs/02-接口契约.md`](docs/02-接口契约.md)，改接口先改那份文档，再改代码。**

## 一句话说清职责划分

> 固件管**实时与安全**（运动学、限位、灯光渐变、驼背提醒、断连回零）；
> 上位机管**感知与决策**（视频、视觉、语音、LLM、面板）。
> **视频绝不经过 ESP32**——1080p25 约 3~4 Mbps，ESP32 没有硬件编码器，转发会拖死运动控制。

## 分层

```
lamp_host/
├── config/    settings.yaml 的唯一读取处，代码里不写死地址和阈值
├── video/     I1 视频流：单路 RTSP 解码，多消费者共享（视觉 + 面板同源）
├── vision/    S02 检测与姿态估计 —— 待实现
├── voice/     I4 音频源（USB 麦主 / 摄像头 PCMA 音轨兜底）+ NLS 与百炼 Paraformer
├── link/      I2 调控：文本行协议，所有下行命令的唯一入口，含越界拦截
├── brain/     I3 认知层：context.py 管上下文、llm.py 接百炼、brain.py 定契约与工具表
├── panel/     S03 本机 USB 联合控制台 + S04 网络调试面板（FastAPI + WebSocket + MJPEG）
└── runtime.py 组合根，一条命令拉起全部
```

## 当前完成度（2026-12-05）

| 模块 | 文件 | 状态 |
|---|---|---|
| 配置 | `config/settings.py` + `config/settings.yaml` | ✅ 可用，支持 `LAMP_CFG` 环境变量换配置 |
| 视频 | `video/source.py` | ✅ 可用。单线程解码、只留最新帧、断线 2s 自动重连、`subscribe()` 多消费者 |
| 调控 | `link/device_link.py` | ✅ 可用。哨兵同步、`EVT` 分流、越界拦截、`status` 全字段解析、**断线指数退避重连** |
| 音频 | `voice/audio.py` | ✅ 可用。`build_audio_source()` 先 USB 后摄像头，打不开自动回落 |
| 语音云端 | `voice/nls.py` | ✅ **真 HTTP 接口**（CreateToken 签名 / 一句话识别 / 语音合成），零 SDK 依赖。11 条 mock 测试 |
| 语音闭环 | `voice/pipeline.py` | ✅ 可用。能量 VAD 断句 → ASR → `on_utterance` → TTS 播放，独立线程 |
| 上下文 | `brain/context.py` | ✅ 可用。世界状态由 `EVT` 刷新、按轮裁剪、工具结果回填、记忆 KV |
| 决策 | `brain/llm.py` | ✅ **真 HTTP 接口**（OpenAI 兼容 `/chat/completions`），含重试、用量统计、`FallbackBrain` 降级。百炼工具调用联调见下文 |
| 视觉 | `vision/base.py` | ⚠️ 骨架。`Detector` 协议 + `NullDetector` + **驼背判定 `HunchMonitor`（已测）** + 像素映射。YOLO/MediaPipe 待 S02 |
| 面板 | `panel/` | ✅ S03 本机 USB 联合控制台 + S04 网络调试面板（画面/检测框/骨架、灯光/位姿/动作、集中日志，38 条单测） |

也就是说：**「摄像头 → 上位机 → ESP32 → 舵机」这条通路已经通了，「看懂了做什么决定」这层上下文与决策已就位，
缺的是视觉模型（S02）和真实云端 key 的现场验证；面板（S04）已经可以独立演示。**

测试：`python -X utf8 -m unittest discover -s tests`，覆盖上下文、云端 HTTP（mock 服务端）、
链路协议、断线重连、驼背判定、S03 USB 控灯/控臂/联合控制台，以及 S04 面板接口与渲染。
全部测试不需要硬件、不需要 key、不需要外网。

## 上下文层怎么工作

`ContextManager` 是唯一的装配处，`DashScopeBrain` 只发请求、不拼 messages。一轮固定顺序：

```
note_utterance → snapshot → brain.handle → execute → note_action → note_reply
```

三类数据分开存：世界状态（模式/姿态/灯光/物体，只留当前值）、对话流水（按轮裁剪，超限压成摘要）、
最近动作（只留 3 条，渲染进 system prompt 的「刚才做了什么」）。裁剪不调 LLM——断网时不能因为要摘要把链路卡死。

不连硬件也能验证这一层：

```bash
python -m lamp_host.runtime --say "亮一点" --offline --dump   # 打印组装好的 messages
python -m unittest discover -s tests -v                       # 234 条单测（含 38 条面板、23 条 3D 调试器、语音播报链路）
```

有 key 想试真模型：`set DASHSCOPE_API_KEY=sk-xxx` 然后加 `--real-brain`。
没 key、超时、限流都会抛 `BrainUnavailable`，`FallbackBrain` 捕获后只降级一次，后续直接用本地规则，不会反复打云端。

## 机械臂 3D 调试器（`tools/arm_viewer/`）

下发坐标前先看目标够不够得着，运动中看实际关节与位姿。**只绑 127.0.0.1，不联网；默认只读，只有显式加 `--allow-motion` 才能下发运动命令。**

```bash
pip install fastapi uvicorn pyserial        # 仅查看器需要，CI 不装
python -m tools.arm_viewer --port COM10     # 连真机，自动开浏览器（只读）
python -m tools.arm_viewer --port COM10 --allow-motion   # 允许页面下发
python -m tools.arm_viewer --no-serial      # 无设备时用实机回读值演示
```

蓝色模型是串口实时回读（连续动画），粉色是**可拖拽的目标预览**：拖末端黄球设定位置，
页面自动减 `h=12.0` 转固件系并跑逆解，显示关节角、可达状态和**实际 pitch**
（`pose` 只接受 −90~0°，请求值可能被退让）。加 `--allow-motion` 后点「生成并下发」
即可让真机移动到预览位置；不加则只打印命令。`tools/arm_viewer/README.md`
里有运动学单一真源与只读开关的约束。

## 工具调用基准（S11 正确率 / S12 token）

「模型能正确调用工具」不能靠感觉验收。`tools/tool_bench.py` 读一份 YAML 用例表逐条问模型，
比对它实际调了什么，输出两个数：**工具调用正确率** 和 **每轮 token**。

```bash
python tools/tool_bench.py --validate          # 只校验用例表，不花钱（CI 里跑的就是这条）
python tools/tool_bench.py --all               # 跑全部 20 条，打印每条
python tools/tool_bench.py --only A0           # 只跑 A01..A07
python tools/tool_bench.py --json runs/bench.json
```

**加删用例只改 `tools/tool_cases.yaml`，不用动脚本。** 每条用例可以给多种正确方案（`expect` 是方案列表），
参数按子集比较，所以 `{brightness: 30}` 也能匹配 `{brightness: 30, cct: 50}`。
判据是「工具名 + 指定参数全对」，回复文本不参与判定——同一个意思说法太多，卡文本会把好模型判成错。

`--validate` 会检查工具名是否在白名单、id 是否重复、字段是否齐全。CI 里挂了这一步，
所以把 `arm.point_at` 手滑写成 `arm_point_at` 会被当场拦下。

## 跑起来

```bash
pip install -r requirements.txt
python -m lamp_host.runtime --no-panel        # 只跑链路，不启面板
python -m lamp_host.runtime                   # 起链路 + 调试面板，浏览器开 :8080
```

面板默认 `http://127.0.0.1:8080`（`settings.yaml` 的 `panel` 段可改端口）。
它和视觉共用 `rt.video`，**不会另开 RTSP**；推流默认 10fps / JPEG 70 / 最宽 960。

没有机械臂也能把面板完整跑起来：

```bash
python -m lamp_host.panel.fake_device                 # 终端 A：假 ESP32（仅联调）
python -m lamp_host.runtime --cfg config/settings.demo.yaml   # 终端 B：面板连假设备，端口 8090
python -m lamp_host.panel.demo_feed --url http://127.0.0.1:8090   # 终端 C：模拟检测框/骨架
```

浏览器打开 `http://127.0.0.1:8090`。`settings.demo.yaml` 把设备指向本机、摄像头留空，
不会碰真实的 ESP32 / 摄像头；真机演示仍用 `settings.yaml`。

依赖：`opencv-python`、`numpy`、`pyyaml`；面板另需 `fastapi`、`uvicorn`、`websockets`、`Pillow`；
语音另需 `sounddevice`，摄像头音轨兜底需要系统里有 `ffmpeg`。

`StubBrain` 让链路在没接云端时也能跑通，S03 之前所有人都用它联调。

## 地址

| 谁 | 地址 | 说明 |
|---|---|---|
| ESP32 | `192.168.1.23:8266` 或 `lamp.local:8266` | 当 STA 连实验室路由「玖号公寓」，DHCP 拿地址；固件 0.4.0 起注册 mDNS |
| 摄像头 | `192.168.1.10:554` | **走网线**。PC 用 USB 网卡，同网段 `192.168.1.100/24` |
| 面板 | `0.0.0.0:8080` | 本机开 `http://127.0.0.1:8080`；局域网看改 `panel.host` 并注意无鉴权 |

ESP32 **必须当 STA 连路由，不能自己开热点**——PC 只有一个无线网卡，连了 ESP32 热点就同时失去外网，阿里云的 ASR/LLM/TTS 全废。AP 模式只做离线兜底。

摄像头那台 XM530 的无线驱动始终不加载（607 个运行时对象全缺、射频扫不到、断电重启 8 轮仍无热点），**已放弃无线，固定走网线**，不再尝试刷固件。

## 下行命令与上行事件

固件 0.4.0 起，每条文本命令末尾必回一行哨兵：

```
pose 15 0 10 -40 1500
OK pose
```

失败是 `ERR pose`。`DeviceLink._cmd()` 读到哨兵立刻返回，不再靠"静默 150ms"猜应答——网络抖一次就会把半截 `status` 当成完整结果。

固件主动上报走 `EVT`，`_cmd()` 和 `poll()` 都会分流出来交给订阅者：

```
EVT arm.arrived 15.0 0.0 10.0 -40.0
EVT arm.done nod
EVT hunch 32
EVT net sta 192.168.1.23
EVT fault action 3 ABORTED
```

完整命令表和事件表见 `docs/02-接口契约.md`。

## 云端接口（HTTP 与 WebSocket，不装云端 SDK）

| 用途 | 接口 | 认证 | 配置 |
|---|---|---|---|
| 大模型 | `POST {base}/chat/completions`（OpenAI 兼容） | `Authorization: Bearer <key>` | `brain.api_key` / 环境变量 `DASHSCOPE_API_KEY` |
| S03 流式识别 | `wss://dashscope.aliyuncs.com/api-ws/v1/inference` | `Authorization: Bearer <key>` | 本机加密密钥或环境变量 `DASHSCOPE_API_KEY` |
| 取语音 Token | `GET https://nls-meta.{region}.aliyuncs.com/?Action=CreateToken` | AccessKey 签名（HMAC-SHA1） | `voice.access_key_id/secret` |
| 一句话识别 | `POST {gateway}/stream/v1/asr?appkey=...&format=pcm&sample_rate=16000` | `X-NLS-Token` | `voice.appkey` |
| 语音合成 | `POST {gateway}/stream/v1/tts` | `X-NLS-Token` | `voice.appkey` + `tts_voice` |

Token 缓存到过期前 5 分钟再换，不会每次请求都签一遍。

**怎么证明接口是对的**：`python -m unittest tests.test_cloud_api -v`。本地起一个 mock 服务端，
真实发出 urllib 请求，逐项断言 URL、`Authorization`、`X-NLS-Token`、请求体字段、响应解析、
以及 401/500 时是否抛 `BrainUnavailable`。不联网、不需要 key。

真机验证只需要填 key：

```bash
set DASHSCOPE_API_KEY=sk-xxxx
python -m lamp_host.runtime --say "把灯调暖一点" --offline --real-brain
```

能拿到回复就说明链路通；报 `HTTP 401` 就是 key 不对，报 `网络不可达` 就是断网——
错误信息里带服务端原话，不用猜。

## 待办（按人分）

- **S01 孙朝源**：固件侧已完成（`EVT` 上报 + `OK` 哨兵 + mDNS）。剩余：灯罩装好后重测 L4 并 `cfg l4` + `cfg save`
- **S02 李泫铭**：`vision/` 填 YOLO 检测 + MediaPipe 姿态，驼背持续 3s 走 `link.event("hunch")`，物体坐标走 `link.event("object", x, y, z)`
- **S03 李明轩**：百炼实时语音、USB 控灯与控臂、模型工具调用已联调，后续接入整机链路
- **S04 杨瑞**：✅ 网络调试面板已完成（`panel/app.py` + `static/`），浏览器看画面/检测框/骨架、调灯光/位姿/动作、看事件流；S03 的 USB 联合控制台保留在 `panel/__main__.py` / `joint.py` / `ui/`

## S03 本轮演示

演示使用阿里云百炼 Paraformer 实时转写，电脑在本地解析口令。灯板确认后输出亮度和估计耗时，切换模式时还会输出 `mode`。

从仓库根目录执行以下命令准备 Windows 环境。语音识别使用 `DASHSCOPE_API_KEY` 环境变量或已保存在本机的加密密钥。

```powershell
Set-Location host
python -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r requirements.txt
```

准备好环境后，在资源管理器双击仓库根目录的「打开联合测试.cmd」启动[本机 USB 联合控制台](lamp_host/panel/README.md)。下面的命令从 `host` 目录运行。

| 模式 | 口令示例 | 只说模式时 |
|---|---|---|
| 白光 | 「正常白光开到百分之七十」 | 中性白光，55% |
| 暖光 | 「换暖光，开到三成」 | 暖黄色，50% |
| 夜光 | 「开个小夜灯，亮度百分之二十」 | 柔暗的琥珀色，20% |
| 呼吸灯 | 「切换到呼吸模式」 | 暖光约每 3.6 秒渐亮渐暗一次 |
| 彩色呼吸灯 | 「来个彩虹呼吸」 | 红、金、绿、青、蓝、紫轮流渐亮渐暗，每种颜色约 3.6 秒 |
| 海洋氛围灯 | 「来点海洋馆的感觉」 | 深蓝到青蓝的渐变沿灯环流动，约 9 秒一轮，默认 70% |
| 红色警示灯 | 「切到红色警示」 | 红光缓慢脉动，约 2.6 秒一轮，默认 85% |
| 紫色入睡灯 | 「开个助眠灯」 | 低亮度蓝紫、紫色、暖紫缓慢过渡，约 18 秒一轮，默认 35% |

白光、暖光、夜光、海洋、警示和入睡灯都支持 0%～100%。0% 熄灭，100% 是当前模式的最高亮度。选好模式后，可以单独说「亮度调到百分之六十」或「三成」。两种呼吸灯采用固定节奏和亮度变化。所有模式都可以用「关灯」结束。

八种模式需要灯板运行支持场景命令的 S03 `LampSerial` 固件。源码与编译方式见 [ESP32-C3 灯板工程](../esp32c3/README.md)。`--lamp-demo` 和 `--voice-demo` 均支持以上口令。

```powershell
.\.venv\Scripts\python.exe -X utf8 -m lamp_host.runtime --lamp-demo
```

看到录音提示后说一句「把灯亮度调到百分之六十」「把灯调暖一点」或「关灯」。每次启动处理一条口令。灯板换端口时加 `--lamp-port COM编号`，需要指定麦克风时加 `--mic 编号`。配合 `--no-voice` 只读灯板状态，配合 `--say "把灯亮度调到60%"` 测试文字控灯。

演示入口只连接 USB 灯板，关闭语音播报，跳过机械臂、摄像头和大模型。若另行启用框架的大模型，网络请求仅允许阿里云百炼地址。此前的阿里云 NLS 模块留作后续接入，演示无需 NLS AppKey。

2026-12-05 使用合成口令「把灯亮度调到百分之二十五」联调，阿里云识别后，实机返回亮度 25%、冷暖 0。云识别估计句尾到灯板确认 **644.1 ms**，测试后灯板恢复到亮度 0、冷暖 0。

同日现场真人口令「把灯亮度调到百分之六十」「把灯调暖一点」「关灯」均通过，估计句尾到灯板确认依次为 **746.3、838.5、871.5 ms**。真人调冷这一轮未获得有效音频，改用合成口令「换冷光」补测，灯板确认冷暖为 0，耗时 **483.0 ms**。最后独立查询灯板为亮度 0、冷暖 0。

### 语音控机械臂

机械臂演示通过 USB 串口连接现有 LampArm 0.2.0，默认 COM8。灯板和机械臂演示分别启动。机械臂演示只支持「把机械臂抬高一点」「把机械臂降低一点」，每次移动 1 厘米，动作前确认位姿已知、关节读数有效、逆解状态正常。

```powershell
.\.venv\Scripts\python.exe -X utf8 -m lamp_host.runtime --arm-demo --no-voice
.\.venv\Scripts\python.exe -X utf8 -m lamp_host.runtime --arm-demo
```

第一条 Python 命令只读位姿，第二条接百炼识别口令并打印解析的升降量。在有人现场确认动作范围清空后，第二条命令加 `--enable-arm-motion` 才能下发实际动作。每轮只发一次，记录主控确认和首个舵机位置变化；云识别提供估计的句尾时间。

2026-12-05 用新框架读取 COM8，机械臂空闲、位姿已知，4 号舵机位置 259。升降两个合成口令经真实百炼分别解析为 +1 和 −1 厘米，只读测试中机械臂保持原姿态。78 项本地测试通过。

同日现场真人说「把机械臂抬高一点」。估计句尾到主控确认 **1220.8 ms**，到检测到舵机位置变化 **1491.1 ms**。动作尚未停稳时立即复查，主控仍忙。随后独立复查通过，机械臂已空闲、位姿有效，末端高度由主控报告的 37.4 cm 到达 38.4 cm。此结果为单次现场样本。

### 百炼大模型工具联调

2026-12-05 对真实阿里云百炼 `qwen-plus` 发送三条测试指令，设备串口使用模拟回执，物体位置由测试输入提供。末轮三条均正确调用工具，并将执行结果回填到回复。

| 测试 | 工具 | 验证结果 | 文本到结果耗时 |
| --- | --- | --- | ---: |
| 亮度 43%、色温控制值 32 | `light.set` | 模拟设备收到 `light 43 32` | 1242.1 ms |
| 指向 (15, 0, 15) cm | `arm.point_at` | 模拟设备收到对应坐标指令 | 1168.3 ms |
| 只查询蓝色杯子位置 | `vision.find` | 返回测试坐标 (18, 5, 8)，无设备指令 | 884.3 ms |

本机默认网络路径曾在 TLS 握手时超时，框架接入百炼改用已验证的 IPv4 直连，保留原域名和证书校验。框架校验指向命令必须有完整坐标，云模型只有文字时标记为无工具调用。80 项本地测试通过。

### 同一个窗口交替控制灯和机械臂

```powershell
.\.venv\Scripts\python.exe -X utf8 -m lamp_host.runtime --voice-demo --no-voice
```

去掉 `--no-voice` 启动语音，同一窗口逐句判断设备，听到提示后可交替说「开灯」「把机械臂降低一点」「关灯」。默认机械臂只识别并打印升降量，确认现场安全后可另加 `--enable-arm-motion`。说「结束演示」或按 Ctrl+C 退出。等待下一次录音提示再说下一句。

联合入口通过 84 项本地测试。使用合成口令和真实百炼，按顺序分流为灯板、机械臂、灯板。实机灯板确认亮度 40% 和关灯，耗时 404.6 ms 和 383.0 ms。机械臂只读，升降量正确解析为 −1 cm。

现场在同一个窗口依次说「开灯」「把机械臂降低一点」「关灯」。灯板确认亮度 55%，机械臂执行下降 1 cm，灯板确认亮度 0%。估计句尾到灯板确认或检测到舵机位置变化的耗时依次是 **923.7、1474.5、1099.5 ms**，三条均低于 2 秒。

联合窗口遇到百炼 WebSocket 超时时自动重连，连续两次重连均失败后退出。重连只恢复收听，设备动作只随收到的新口令执行。支持「把机械臂调高一点」「再把机械臂调低一点」「把灯开到 20% 的亮度」「把灯调成暖光灯」等现场说法。
