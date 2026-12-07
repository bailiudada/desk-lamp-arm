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
├── voice/     I4 音频源（USB 麦主 / 摄像头 PCMA 音轨兜底）+ ASR/TTS —— 音频侧已完成，ASR/TTS 待接
├── link/      I2 调控：文本行协议，所有下行命令的唯一入口，含越界拦截
├── brain/     I3 认知层：context.py 管上下文、llm.py 接百炼、brain.py 定契约与工具表
├── panel/     S04 Web 调试面板 —— 待实现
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
| 决策 | `brain/llm.py` | ✅ **真 HTTP 接口**（OpenAI 兼容 `/chat/completions`），含重试、用量统计、`FallbackBrain` 降级。**没有 key 未实测** |
| 视觉 | `vision/base.py` | ⚠️ 骨架。`Detector` 协议 + `NullDetector` + **驼背判定 `HunchMonitor`（已测）** + 像素映射。YOLO/MediaPipe 待 S02 |
| 面板 | `panel/` | ❌ 只有 `README.md` 接口约定，代码待 S04 |

也就是说：**「摄像头 → 上位机 → ESP32 → 舵机」这条通路已经通了，「看懂了做什么决定」这层上下文与决策已就位，
缺的是视觉模型（S02）和面板（S04）两块的具体实现。**

测试：`python -m unittest discover -s tests` → **65 条全绿**，覆盖上下文、云端 HTTP（mock 服务端）、
链路协议、断线重连、驼背判定。全部不需要硬件、不需要 key、不需要外网。

## 上下文层怎么工作

`ContextManager` 是唯一的装配处，`DashScopeBrain` 只发请求、不拼 messages。一轮固定顺序：

```
note_utterance → snapshot → brain.handle → note_reply → execute → note_action
```

三类数据分开存：世界状态（模式/姿态/灯光/物体，只留当前值）、对话流水（按轮裁剪，超限压成摘要）、
最近动作（只留 3 条，渲染进 system prompt 的「刚才做了什么」）。裁剪不调 LLM——断网时不能因为要摘要把链路卡死。

不连硬件也能验证这一层：

```bash
python -m lamp_host.runtime --say "亮一点" --offline --dump   # 打印组装好的 messages
python -m unittest discover -s tests -v                       # 23 条上下文单测
```

有 key 想试真模型：`set DASHSCOPE_API_KEY=sk-xxx` 然后加 `--real-brain`。
没 key、超时、限流都会抛 `BrainUnavailable`，`FallbackBrain` 捕获后只降级一次，后续直接用本地规则，不会反复打云端。

## 跑起来

```bash
pip install -r requirements.txt
python -m lamp_host.runtime --no-panel        # 只跑链路，不启面板
python -m lamp_host.runtime                   # 面板未实现时等同 --no-panel
```

依赖：`opencv-python`、`numpy`、`pyyaml`；语音另需 `sounddevice`，摄像头音轨兜底需要系统里有 `ffmpeg`。

`StubBrain` 让链路在没接云端时也能跑通，S03 之前所有人都用它联调。

## 地址

| 谁 | 地址 | 说明 |
|---|---|---|
| ESP32 | `192.168.1.23:8266` 或 `lamp.local:8266` | 当 STA 连实验室路由「玖号公寓」，DHCP 拿地址；固件 0.4.0 起注册 mDNS |
| 摄像头 | `192.168.1.10:554` | **走网线**。PC 用 USB 网卡，同网段 `192.168.1.100/24` |
| 面板 | `0.0.0.0:8080` | 浏览器打开（待 S04） |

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

## 云端接口（全部走 HTTP，不装 SDK）

| 用途 | 接口 | 认证 | 配置 |
|---|---|---|---|
| 大模型 | `POST {base}/chat/completions`（OpenAI 兼容） | `Authorization: Bearer <key>` | `brain.api_key` / 环境变量 `DASHSCOPE_API_KEY` |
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
- **S03 李明轩**：`voice/` 接阿里云 ASR/TTS；`brain/llm.py` 已写好 DashScope 调用与降级，剩下的是**拿 key 实测**、调 persona 与工具描述、把 ASR 文本接到 `runtime.on_utterance()`
- **S04 杨瑞**：`panel/` 用 FastAPI + WebSocket 订阅 `video` 和 `link`，浏览器看画面 + 敲命令 + 看事件流
