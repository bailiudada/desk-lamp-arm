# lamp-host — 机械臂台灯上位机

PC 侧运行时与工具集，与两个固件工程（`esp32/`、`esp32c3/`）同级。上位机负责感知、决策与人机接口；实时控制与硬件安全由固件负责。

**接口契约见 [`docs/02-接口契约.md`](docs/02-接口契约.md)。**

## 1. 分层与模块

```
lamp_host/
├── config/        settings.yaml 读取（LAMP_CFG 可切换配置文件）
├── video/         UVC / RTSP 视频源，单路帧缓存
├── vision/        YOLO 检测 + 骨架/驼背 + 跟踪 + 深度/标定 + state.json / scene_v1 / A4 纸面坐标输出
│   ├── yolo.py         YOLO11n 检测器 / YOLO11n-pose 姿态
│   ├── posture.py      前倾角与前倾判定
│   ├── track.py        IoU 物品跟踪（稳定 id）
│   ├── scene.py        场景摘要
│   ├── statefile.py    原子写入 state.json
│   └── demo.py         python -m lamp_host.vision.demo 入口
├── voice/         音频与云端语音
│   ├── audio.py        USB 麦克风 / 摄像头音轨音频源
│   ├── nls.py          阿里云 NLS（Token、一句话识别、语音合成）
│   ├── paraformer.py   百炼 Paraformer 流式识别与 WebSocket 工具
│   ├── pipeline.py     能量 VAD → ASR → on_utterance → TTS 播放
│   ├── speaker.py      播报器（CosyVoice 云端优先 / Windows SAPI 兜底）
│   ├── lamp.py         第三周情景调光口令解析
│   └── offline.py      本地口令白名单解析与本机 Paraformer 识别
├── link/          下行控制与 USB 直连通道
│   ├── device_link.py  DeviceLink、SerialTransport、TcpTransport、EVT 分流
│   ├── lamp_usb.py     USB 灯板文本协议
│   ├── arm_usb.py      USB 机械臂旧协议演示通道
│   └── utterance.py    控制语句归一化
├── brain/         认知与上下文
│   ├── context.py      ContextManager、世界状态、裁剪、工具结果回填
│   ├── llm.py          DashScopeBrain（OpenAI 兼容）、FallbackBrain
│   └── brain.py        Plan/ToolCall 契约、工具 schema、StubBrain
├── panel/         S04 Web 调试面板与 S03 USB 联合控制台
├── tools/         arm_viewer（3D 预览）、tool_bench（工具基准）
├── runtime.py     组合根
├── voice_demo.py  第三周语音联调入口
├── world.py       桌面系 ↔ 固件系换算（唯一实现）
└── cloud.py       阿里云端点与 IPv4 直连 HTTPS/WS 封装
```

### 职责边界

- **视频不经过 ESP32**：相机直连 PC，视觉推理与面板共用视频帧。
- **越界坐标在 `DeviceLink` 拒绝**：`pose()` 先按 `safety.pose_bounds` 校验，再经 `world.py` 减去 `h` 转固件系。
- **固件离线可活**：主控固件独立执行限位、动作、灯光渐变与行为规则，不依赖 PC 在线。

## 2. 配置（`config/settings.yaml`）

| 段 | 主要字段 | 说明 |
|---|---|---|
| `world` | `desk_height_cm: 12.0` | 桌面到肩轴的竖直距离 `h`；桌面系→固件系只减这一项 |
| `device` | `host`, `port`, `connect_timeout_s`, `cmd_timeout_s`, `reconnect_backoff` | 主控 TCP 地址（也可通过 `serial_port` 走串口） |
| `camera` | `uvc_index`, `stream_vision`, `stream_panel` | UVC 摄像头或 RTSP 回退流 |
| `audio` | `primary`, `fallback`, `usb_device`, `sample_rate` | USB 麦克风主用，摄像头音轨兜底 |
| `voice` | `asr_provider: dashscope`, `tts_provider: dashscope`, `mic`, `natural_tts`, `speak_reply`（旧 NLS 字段 `appkey`/`access_key_*` 保留但不再使用） | 主 `runtime.py` 走百炼流式：Paraformer 听写 + CosyVoice（超时降级 Windows 本地语音），密钥取 `DASHSCOPE_API_KEY` 或 DPAPI `dashscope.key` |
| `brain` | `model`, `base_url`, `enable_thinking`, `temperature`, `timeout_s`, `api_key`, `persona` | 默认 `qwen3.7-flash-2026-07-15`，关闭思考链，`temperature=0.0` |
| `panel` | `host`, `port`, `fps`, `jpeg_quality`, `max_width` | 默认 `127.0.0.1:8080` |
| `vision` | 检测/姿态模型、跟踪、驼背阈值、`depth` 段 | `depth.enabled` 默认 `false` |
| `safety` | `pose_bounds` | 固定 `x [0,37]`、`y [-37,37]`、`z [10,34.2]`、`pitch [-77.3,0]` |

配置读取入口为 `lamp_host/config/settings.py`；环境变量 `LAMP_CFG` 可指向自定义 YAML（如 `settings.demo.yaml`）。

## 3. 控制链路与协议

`DeviceLink` 是唯一的下行入口，支持 TCP（`TcpTransport` / `ReconnectingTcpTransport`）与 USB 串口（`SerialTransport`，115200，DTR/RTS 置低避免复位）。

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
| `roll(deg,ms)` | `roll DEG T` | 灯头自转 |
| `action(name)` | `action NAME` | 播放动作 |
| `light(bri,cct)` | `light BRI CCT` | 静态亮度/色温（CCT 0 暖，100 冷） |
| `light_mode(mode,bri)` | `lightmode MODE BRI` | 8 种场景灯效；mode ∈ white/warm/night/breath/rainbow/ocean/warning/sleep |
| `mode(name)` | `mode NAME` | manual/idle/follow/alert/talk |
| `event(kind,x,y,z)` | `event KIND X Y Z` | object/lost/hunch/posture/voice/voiceend |
| `sync()` / `stop()` / `home()` | `sync` / `stop` / `home` | 位姿对齐 / 急停 / 回零 |

`status()` 返回 `ArmState`（mode、busy、light_bri/cct、light_module、pose_known、net、l4 等）。

## 4. 上下文与大脑

一轮固定顺序：

```
note_utterance → snapshot → brain.handle → execute → note_action → note_reply
```

- `ContextManager`：维护世界状态（设备在线、模式、位姿、灯光、物体列表）、对话历史（按轮数与字符上限裁剪）、最近动作（最多 3 条）、KV 记忆。
- `DashScopeBrain`：直接请求百炼 OpenAI 兼容接口 `POST {base}/chat/completions`；返回结构化 `Plan(calls, reply)`。
  - 工具：`arm.point_at`、`arm.action`、`arm.home`、`light.set`、`light.preset`、`vision.find`、`vision.describe`、`memory.*`。
  - 对明确调光请求按规则生成 `tool_choice`（`_tool_choice()`），减少模型在正文里模拟函数调用。
  - 密钥优先级：`brain.api_key` → `DASHSCOPE_API_KEY` → 本机 DPAPI 密钥 `%LOCALAPPDATA%\S03_VoiceControl\dashscope.key`（`paraformer.local_key()`）。
- `FallbackBrain`：云端不可用、超时或未配置密钥时降级到 `StubBrain`，只降级一次，不阻塞会话。
- `Runtime.execute(plan)`：本地工具（`vision.find`、`vision.describe`、`memory`）直接处理；设备工具经 `DeviceLink` 下发并回填结果。

本地检查上下文：

```bash
python -m lamp_host.runtime --say "亮一点" --offline --dump
```

## 5. 第三周语音链路（`voice_demo.py`）

入口：

```bash
python -X utf8 -m lamp_host.voice_demo --speaker-test
python -X utf8 -m lamp_host.voice_demo --choose-arm-port --offline --count 1
python -X utf8 -m lamp_host.voice_demo --arm-port COM10 --state runs/state.json --enable-motion --count 20
python -X utf8 -m lamp_host.voice_demo --arm-port COM10 --offline-voice --count 5
```

### 命令行参数

| 参数 | 说明 |
|---|---|
| `--cfg PATH` | 指定配置 |
| `--arm-port PORT` / `--choose-arm-port` | 主控 USB 串口或交互选择；省略时按配置走 TCP |
| `--state PATH` | 视觉输出 `state.json` 路径（默认 `runs/state.json`） |
| `--count N` | 轮数（默认 20） |
| `--mic N` | 指定输入设备索引 |
| `--log PATH` | 逐轮 JSONL 记录（默认 `runs/voice-acceptance.jsonl`） |
| `--say TEXT` | 文字只跑一轮 |
| `--enable-motion` | 允许机械臂照射动作 |
| `--offline` | 文字输入 + 本地固定口令 + Windows 本地播报 |
| `--offline-voice` | 本机 Paraformer 识别 + 本地播报（仅控灯，不允许运动） |
| `--speaker-test` | 只试播报音色 |

### 每轮流程

1. **输入**：
   - 在线：`paraformer.recognize()`（百炼实时 WebSocket）；
   - `--offline-voice`：`offline.recognize_local()`（sherpa-onnx + 本地模型）；
   - 云端识别失败时自动降级为文字输入，并继续用本地播报。
2. **刷新视觉**：`read_detections()` 读取最近 2.5 秒内的 `state.json`，写入 `ContextManager.state.objects`。
3. **意图判断**：
   - 否定句 → 拒绝执行并回复确认要求；
   - 控灯口令 → `voice/lamp.py::parse_voice_lamp()` → `_lamp()` → `DeviceLink.light()` / `light_mode()`；
   - 查坐标（含「在哪/位置/坐标」）或照射（含「照/指向/打光」）→ `_target()`；
   - 其他 → 大脑生成回复/工具计划。
4. **回复与播报**：`WindowsSpeaker.speak()`。
5. **落盘**：`runs/voice-acceptance.jsonl`，字段包含 `session`、`trial`、`text`、`reply`、`source`、`tools_ok`、`target`、`asr_source`、`tts_source`、`speech_to_play_ms`、`software_pass`、错误信息等。

### 灯光口令

本地解析支持开灯/关灯、绝对/相对亮度、色温冷暖调节、场景切换与情景语句。默认场景表（`link/lamp_usb.py::_MODE_SETTINGS`，冷热以灯板 `warmth` 表示）：

| 模式 | 默认亮度 | warmth | 说明 |
|---|---:|---:|---|
| white | 55 | 0 | 白光/冷白 |
| warm | 50 | 100 | 暖光 |
| night | 20 | 100 | 夜灯 |
| breath | 35 | 100 | 呼吸灯（固定亮度） |
| rainbow | 60 | 0 | 彩色呼吸（固定亮度） |
| ocean | 70 | 0 | 海洋渐变 |
| warning | 85 | 0 | 红色警示 |
| sleep | 35 | 0 | 入睡氛围 |

`voice/lamp.py` 额外支持：

- 「专注写代码，光调冷一点亮一点」→ `brightness=90, cct=70`；
- 「太刺眼了」→ 亮度降低 10 个百分点（最低 0）。

场景模式下请求调亮度会带场景重新下发 `lightmode`（呼吸/彩虹固定亮度会拒绝调亮度）；「关灯」下发 `light 0 cct`。

### 播报器（`voice/speaker.py`）

- 在线模式（`WindowsSpeaker(natural=True)`）：
  1. 先用百炼 WebSocket 调 CosyVoice `cosyvoice-v3-flash`（`longwan_v3`），等待上限 1.35 秒，且受句尾后总截止时间约束；
  2. 超时、断网、无密钥或云端错误时，退回 Windows `System.Speech` 中文语音（PowerShell 合成 WAV + `winsound` 播放）；
  3. `last_source` 标记 `cosyvoice` 或 `windows`。
- 离线模式（`natural=False`）：始终使用 Windows 本地中文语音，无网络请求；本地播报不需要额外模型。
- 离线识别（`voice/offline.py`）：固定口令表整句匹配；依赖 `sherpa-onnx==2.0.4` 与本地模型目录 `host/models/sherpa-onnx-paraformer-zh-small-2024-03-09/`（模型未随仓库分发）。

### 坐标与照射规则

`voice_demo.read_detections()` 读取 `state.json` 的 `ts` 与 `detections[]`：

- **标定结果**：带 `frame=desk`、`unit=cm`、`valid=true`、`n_points>=30` 且 `x/y/z` 为有限数值时，作为有效测量，可用于查询与照射；`valid=false` 时坐标为 null，查询回复「有效点云不足」。
- **近似结果**（当前主视觉引擎输出）：无 schema 字段（仅有 `name/x/y/z`、`z=0`）或 `mode=approx` 且数值有限时标记 `approx=True`：
  - 查询回复「`<名字>`的近似桌面坐标约为 x、y、z 厘米（未深度标定）」；
  - 照射请求直接拒绝：「`<名字>`目前只有未标定的近似坐标，不能用于照射」。
- 照射时使用 `illumination_pose()`：出光口位于物体上方 8cm，俯仰 −70°；桌面系坐标经 `DeviceLink.pose()` 校验并转固件系。
- 查询/照射前需要 `text` 中精确包含 `detections[].name` 且仅匹配一个对象；多个匹配时要求指定唯一物品。

## 6. 视觉与 `runs/state.json`

`python -m lamp_host.vision.demo --state runs/state.json` 每秒原子覆盖写入最新一帧：

```json
{
  "source": "vision",
  "ts": 1765000000.123,
  "frame": {"width": 640, "height": 480},
  "depth": {"available": true, "fx": 570.34, "fy": 570.34, "cx": 320.0, "cy": 240.0},
  "detections": [
    {"id": 1, "name": "杯子", "conf": 0.9,
     "box": [x1, y1, x2, y2], "center": [cx, cy],
     "frame": "desk", "unit": "cm",
     "x": 21.4, "y": 7.8, "z": 12.0,
     "n_points": 1840, "valid": true, "reason": null, "mode": "approx"}
  ],
  "pose": {"present": false, "status": "unknown"}
}
```

- 坐标字段：`frame/unit/x/y/z/n_points/valid/reason/mode`（见 [`../docs/坐标系规范.md`](../docs/坐标系规范.md)）。
  - `mode=approx`（未开深度或未标定）：`x` 纵深、`y` 横向、`z=0`，仅可用于查询，照射被拒绝；
  - `mode=depth`（引擎收到 depth 帧且有 4×4 外参文件）：框内有效点云 x/y 中位数 + z 90 分位；无深度/点数不足时 `valid=false`，坐标为 null，`reason ∈ no_depth/sparse/no_calib/low_conf/out_of_desk`；
  - 4×4 外参 T 目前尚未实测标定：`vision.depth.calib` 指向 `Calib.save()` 产物（`Calib.from_points` 求 T，残差均值 ≤10mm、最大 ≤15mm）。
- 深度后端：`vision.depth.backend: openni2`（Astra Pro 老款 OpenNI 协议）；`vision.depth.openni2_dir: null` 时读 `OPENNI2_REDIST`；另有 `enabled/calib/color_hfov_deg/color_vfov_deg/min_points/max_range_cm` 等键（以 `config/settings.yaml` 为准）。实测 640×480@30 1mm，有效点约 88%。demo 默认按 `vision.depth.enabled` 开深度（`--no-depth` 关、`--dll-dir/--calib` 覆盖路径、`--depth` 强制开）；彩色检测框按视场角近似映射到深度框（未做 D2C），再按 `Calib` 输出桌面系坐标；`tools/calib_T.py` 用 A4 纸生成 4×4 外参 `host/calib/latest_T.json`。
Astra Pro 的现场验证结果、手机 ArUco 标定和重定位命令见 [S02 视觉常用操作](../docs/S02视觉常用操作.md)。

- 相机：UVC 按 DirectShow 名字选（`camera.uvc_index: astra`，`--camera astra`），DSHOW 优先、冷启动改格式约 10s；MJPEG 640×480@30。
- `--ai-state runs/ai_scene.json`：`scene_v1` 精简快照，默认每 2 秒覆盖写（`--ai-jsonl` 追加一行/次，`--ai-every` 可调）；字段 `v/ts/updated/frame/person/objects/count/truncated/skeleton_order/note`，`person` 含 17 点 `skeleton` 与 `posture`，不取代 `state.json`。
- A4 纸面坐标（`vision/paper.py`）：先 `python tools/paper_calib.py --camera astra` 拍一张、依次点 4 个纸角 P0→P1→P2→P3 保存到 `host/calib/paper_a4.json`（P0→P1 是长边 = x 正方向，P0→P3 是短边 = y 正方向，原点 = 纸中心，单位 cm）；然后 `python tools/paper_phone.py --camera astra --target 手机`，每 0.5s 原子覆盖写 `host/runs/paper_phone.json`（`--out` 可改）和标注图 `host/runs/paper_phone.png`。JSON 含 `paper`（尺寸/原点/轴）、`detections[]`（每个检测物在纸面的 `x/y`、`in_paper`、`footprint_cm`）与 `phone`（手机相对纸的 `x/y/distance_cm`）；框中心经单应变换投到纸面，要求纸平放、相机和纸不移动。
- 无标记自定位（`vision/relocalize.py`，第四周 S1）：灯座被毛绒罩住无法贴标定板时，把整个桌面场景当参照。先确保 `host/calib/latest_T.json` 有效（`tools/calib_T.py` 生成），再 `python tools/map_capture.py --name desk1` 开窗口采集多帧 RGB-D（画面变化且间隔≥1s 自动抓帧、空格手动抓帧、A 开关自动、Q/B 结束并建图；`--no-window --duration --max-frames` 无头；`--build-only` 用已有帧重建），地图存 `host/maps/<name>/`（`frames/`、`capture.json`、`map.npz`、`map_meta.json`，`maps/latest.json` 指向最新）。摄像头被挪动后 `python tools/map_relocalize.py` 用 ORB 匹配 + 深度 3D 点 + `solvePnPRansac` 求新的 T，重投影中位 ≤8px 才写回 `host/calib/latest_T.json`（旧文件 `.bak`；`--dry-run` 只看结果），失败会打印原因且不覆盖原标定；环境变动大就重新采集地图。
- `YoloDetector` / `YoloPose` 首次运行会下载 `yolo11n.pt` / `yolo11n-pose.pt`，模型文件也可预先放入 `host/`；当前检测类别是 COCO 80（38 个中文名），非 COCO 桌面物品需要自训后再替换 `vision.detector`。

## 7. 面板、3D 调试器与工具

### S04 Web 调试面板

```bash
python -m lamp_host.runtime      # 默认启动运行时 + 面板 :8080
python -m lamp_host.runtime --no-panel
```

- 浏览器访问 `http://127.0.0.1:8080`；默认只监听本机。
- 实时画面、检测框/姿态骨架、灯光/位姿/动作控制、事件流与日志；默认 10fps / JPEG 70 / 最宽 960。
- 无硬件演示：

```bash
python -m lamp_host.panel.fake_device
python -m lamp_host.runtime --cfg config/settings.demo.yaml
python -m lamp_host.panel.demo_feed --url http://127.0.0.1:8090
```

另保留 S03 本机 USB 联合控制台：`python -m lamp_host.panel`（`panel/__main__.py`，由 `打开联合测试.cmd` 启动）。

### 机械臂 3D 调试器（`tools/arm_viewer/`）

```bash
python -m tools.arm_viewer --port COM10                  # 只读实时模型
python -m tools.arm_viewer --port COM10 --allow-motion   # 允许页面下发
python -m tools.arm_viewer --no-serial                   # 无串口演示
```

- 只绑定 `127.0.0.1`；默认只读，必须显式加 `--allow-motion` 才注册 `/api/move`、`/api/joint`。
- 蓝色模型为串口回读，粉色为目标模型；可拖拽末端、生成并下发；面板显示腕俯仰（ID3）控制与固定安全限位。
- 逆解与桌面系/固件系换算与固件 `Kinematics` 一致，安全限位固定：x 0–37、y ±37、z 10–34.2、pitch −77.3–0。

### 工具调用基准

```bash
python tools/tool_bench.py --validate
python tools/tool_bench.py --all
python tools/tool_bench.py --only A0
python tools/tool_bench.py --json runs/bench.json
```

用例表在 `tools/tool_cases.yaml`，按工具名与参数子集判定，不比较回复文本。

## 8. 云端接口

| 用途 | 地址 | 认证/配置 |
|---|---|---|
| 大模型 | `POST {base}/chat/completions`（OpenAI 兼容） | `Authorization: Bearer <key>`；`brain.api_key` / `DASHSCOPE_API_KEY` / 本机加密密钥 |
| 流式识别 | `wss://dashscope.aliyuncs.com/api-ws/v1/inference` | `paraformer.configuration()`（同上密钥） |
| 流式合成（播报） | 同上 WebSocket，`function=SpeechSynthesizer` | 同上密钥 |
| 取 Token | `GET https://nls-meta.{region}.aliyuncs.com/?Action=CreateToken` | `voice.access_key_id/secret` |
| 一句话识别 | `POST {gateway}/stream/v1/asr?appkey=...&format=pcm&sample_rate=16000` | `X-NLS-Token` |
| 语音合成 | `POST {gateway}/stream/v1/tts` | `X-NLS-Token`，`voice.appkey` + `tts_voice` |

- 阿里云端点仅允许 `dashscope.aliyuncs.com` 等白名单地址；HTTP/WS 默认走系统代理，`LAMP_DIRECT=1` 时强制直连。
- `runtime.py` 主语音线程已改用百炼流式接口（`voice/bailian_pipeline.py`，与 `voice_demo` 同一套）：只要 `DASHSCOPE_API_KEY` 或 DPAPI `dashscope.key` 可读且麦克风可用就自动启动；NLS 的 `voice.appkey`/AccessKey 不再使用（`voice/nls.py` 仅保留兼容旧脚本）。

## 9. 测试与运行

```bash
pip install -r requirements.txt
python -X utf8 -m unittest discover -s tests
python -m unittest tests.test_cloud_api -v         # 云端 HTTP/WS mock
```

测试覆盖：配置、上下文、工具契约、云端 HTTP/WS、链路协议/重连、串口传输、语音 pipeline、语音播报、`voice_demo`、离线口令、视觉基础/跟踪/姿态/深度/标定/无标记重定位/scene_v1、面板、3D 调试器。全部测试不需要硬件、密钥或外网。

## 10. 当前限制

- `runtime.py` 主语音依赖百炼密钥和可用麦克风：缺任一项启动时会打印原因并自动关闭语音（面板/文字对话不受影响）；`settings.yaml` 的旧 `voice.appkey`/AccessKey 字段已废弃。
- 离线语音识别需要手动放置模型到 `host/models/sherpa-onnx-paraformer-zh-small-2024-03-09/`，未随仓库提供。
- 主视觉深度已接（OpenNI2），但 4×4 外参 T 尚未实测标定：未开深度/未标定时输出 `mode=approx`（仅查询），开深度无标定文件返回 `valid=false, reason=no_calib`；语音照射需等 `mode=depth` 的有效点云。
- 主控 `OK light` / `OK lightmode` 只确认收到命令并发出 UART 帧，灯板无回传确认。
- `safety.max_speed_deg_s` 当前未用于计算 `pose` 的时长，运动速度由固件轨迹规划控制。
