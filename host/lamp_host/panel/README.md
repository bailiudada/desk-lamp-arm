# panel/ 下的两套面板

本目录有两套互不影响的入口，按需使用。

## A. 本机 USB 联合控制台（S03）

按[上位机说明](../../README.md#s03-本轮演示)准备环境后，在资源管理器双击项目根目录的「打开联合测试.cmd」。也可从 `host` 使用虚拟环境运行 `python -m lamp_host.panel`。默认检查灯板 COM7 和机械臂 COM8，必要时可用 `--lamp-port` 和 `--arm-port` 指定串口。

- 方向键支持升降、左转右转和四个斜向。升降每步 1 cm，转向和灯头俯仰每步 3°。单说「机械臂旋转一下」默认左转一小步。
- 八种灯效和亮度均可点按。选中呼吸模式时可切换模式或关灯，亮度由灯效自己控制。
- 点击「开始聆听」接入阿里云百炼。可说「请让机械臂朝左上方抬一点，照着桌角」或「台灯换暖光，亮度调到三成」。网络暂时中断时自动重连，跨设备的合并命令分开说。
- 「操作回执」区显示灯板确认、机械臂运动回读或失败原因。退出按钮释放串口和麦克风。

页面只在本机监听。语音从 `DASHSCOPE_API_KEY` 或本机已保存的加密密钥读取凭据。

```bash
cd host
python -m lamp_host.panel
```

文件：`__main__.py` / `joint.py` / `ui/`。

## B. S04 · 上位机 Web 调试面板

> 浏览器里看实时画面 + 检测框 + 17 点姿态骨架 + 灯光/位姿/关节角，
> 手动调灯光、位姿、动作、模式，右侧集中滚动设备事件、命令结果和对话日志。

面板的职责只有一个：**让人看见链路在干什么**。它不做业务判断，所有动作都落到既有的
`DeviceLink` / `Runtime.on_utterance()`，所以面板出问题不会改变系统的安全边界。

---

## 1. 已实现的能力

| 区域 | 内容 | 数据来源 |
|---|---|---|
| 实时画面 | MJPEG，默认 10fps / JPEG 70 / 最宽 960；检测框、骨架、HUD 在服务端烧进画面 | `rt.video`（与视觉共用一路解码） |
| 检测框 | 物品名、置信度、桌面坐标；中文标签用微软雅黑绘制 | `POST /api/overlay` 或 `panel.hub.set_overlay()` |
| 姿态骨架 | COCO-17 骨架 + 前倾角；≥25° 自动标红并显示「驼背」 | 同上 |
| 灯光 | 亮度/色温滑条、6 组预设；松开即下发 | `DeviceLink.light()` |
| 机械臂 | 世界坐标位姿、8 向点动、12 个动作、5 种模式、回零、回读同步、急停 | `DeviceLink.*` |
| 关节角 | base/shoulder/elbow/wrist（固件 `get` 回显） | 后台 1s 轮询 `status` + `get` |
| 日志 | EVT / 命令 / 工具结果 / 对话 / 系统，按类型筛选、搜索、暂停滚动、导出 | `EventReporter` + 面板自身 |
| 对话 | 文本框走 `Runtime.on_utterance()`，和语音完全同一条决策链路 | `brain` + `voice` |
| 画面 | 暂停、截图、重连、全屏；断流显示占位图而不是转圈 | `FrameEncoder` |

**不会做的事**（有意为之）：

- 不另开一路 RTSP；`panel.encoder` 只读 `rt.video.read(0)` 的最新帧。
- 不缓存旧帧、不排队；处理不过来就丢，保证看到的是「现在」。
- 不在前端做业务判断；模式优先级、限位、逆解可达性全在固件/DeviceLink。
- 不在没有数据时假装有数据；视觉叠加超过 `panel.overlay_ttl_s` 会显示「已过期」。

---

## 2. 启动

### 2.1 正常（真摄像头 + 真 ESP32）

```bash
cd host
pip install -r requirements.txt
python -m lamp_host.runtime
# 浏览器打开 http://127.0.0.1:8080
```

`settings.yaml`：

```yaml
device:
  host: 192.168.1.23      # 或 lamp.local
  port: 8266
camera:
  stream_vision: "rtsp://192.168.1.10:554/user=admin&password=&channel=1&stream=1.sdp?"
panel:
  host: 0.0.0.0
  port: 8080
  fps: 10
  jpeg_quality: 70
  max_width: 960
```

### 2.2 没有机械臂（假设备）

```bash
# 终端 A：模拟 ESP32 的 8266 文本协议（只监听 127.0.0.1）
python -m lamp_host.panel.fake_device --port 8266

# 终端 B：启动上位机 + 面板（无摄像头演示配置，端口 8090）
python -m lamp_host.runtime --cfg config/settings.demo.yaml
```

浏览器打开 `http://127.0.0.1:8090`。

`fake_device` 会按固件 0.4.0 的格式回 `status` / `get` / `OK` / `ERR`，
并在 `pose` / `action` / `mode` / `event hunch` 后补 `EVT`，用来验证面板的在线状态、
关节角、事件流和控制按钮。**它不是真机，不参与正式演示。**

### 2.3 没有摄像头（本地视频 / 占位）

把 `camera.stream_vision` 指向一个本地 mp4（面板会按源帧率播放，见 §6.4），
或者留空：面板显示「摄像头离线」占位图，状态、灯光、对话、命令仍然可用。

### 2.4 没有 S02（模拟检测框/骨架）

```bash
python -m lamp_host.panel.demo_feed --url http://127.0.0.1:8090 --fps 8
```

数据带 `source: demo_feed`，界面上会显示为普通叠加数据；**它不产生真实视觉结果**。
S02 正式接入后关掉这个脚本即可。

---

## 3. 文件与数据流

```
panel/
├── app.py          FastAPI 路由 / WebSocket / MJPEG / 控制接口 / 启动 uvicorn
├── hub.py          事件环 + 订阅者背压 + 视觉叠加缓存 + EVT 翻译
├── state.py        后台轮询 status + get，解析成 JSON 快照
├── draw.py         Pillow 画检测框/骨架/HUD，cv2 编码 JPEG
├── video.py        视频线程：只取最新帧、限速、叠加、一份 JPEG 喂所有浏览器
├── fake_device.py  假 ESP32（仅联调）
├── demo_feed.py    模拟检测框/骨架（仅联调）
└── static/         index.html / style.css / app.js（无外部 CDN 依赖）
```

```
摄像头 ──RTSP──> rt.video（单路解码）
                    │
                    ├──> S02 视觉 ──POST /api/overlay──┐
                    │                                  ▼
                    └──> FrameEncoder ──> draw.py ──> MJPEG ──> 浏览器
                                                        ▲
ESP32 ──TCP 8266──> DeviceLink ──EVT──> PanelHub ──WebSocket──┘
                       ▲                    │
                       └── HTTP 控制 ────────┘
```

关键约束：**设备状态由后台线程每秒轮询，HTTP 只读缓存**。
否则每开一个浏览器标签都会打一遍设备，设备离线时页面还会卡在 TCP 超时上。

---

## 4. 接口

| 方法 | 路径 | 说明 |
|---|---|---|
| GET | `/` | 单页界面 |
| GET | `/api/state` | 设备 + 世界状态 + 视频 + 大脑 + 语音 + 面板统计 |
| GET | `/api/events?after=&limit=` | 事件环，断线补拉 |
| GET | `/api/logs.txt` | 最近 1000 条日志下载 |
| POST | `/api/chat` | `{"text":"亮一点"}` → `Runtime.on_utterance()`，线程池执行 |
| POST | `/api/command` | `{"line":"light 60 40"}`，白名单原始命令 |
| POST | `/api/light` | `{"brightness":60,"cct":50}` |
| POST | `/api/pose` | `{"x":15,"y":0,"z":15,"pitch":-30,"ms":1500}` |
| POST | `/api/joint` | `{"base":0,"shoulder":90,"elbow":-45,"wrist":0}` |
| POST | `/api/roll` | `{"deg":0,"ms":300}` |
| POST | `/api/action` | `{"name":"nod"}` |
| POST | `/api/mode` | `{"name":"manual"}` |
| POST | `/api/home` | 模式 idle + `home 1500` |
| POST | `/api/sync` | 回读舵机同步软位姿 |
| POST | `/api/stop` | 急停 |
| POST | `/api/overlay` | S02 投递检测框/骨架（见 §5） |
| POST | `/api/brain/reset` | 允许再次尝试云端 |
| GET | `/api/health` · `/api/docs` | 健康检查 / OpenAPI |
| GET | `/stream.mjpg` · `/snapshot.jpg` | MJPEG / 当前帧 |
| WS | `/ws` | 服务端推：`hello` / `state`（2Hz）/ `event` |

原始命令白名单：`help ver status pose joint roll action light mode stop sync home get diag event cfg`。
`servo` / `scan` 会直接驱动舵机或长时间占用总线，网页不开放，仍用串口工具。

---

## 5. 视觉叠加契约（S02 接入）

### 5.1 数据格式

`POST /api/overlay`（同进程也可以直接 `panel.hub.set_overlay(payload)`）：

```json
{
  "source": "yolo+mediapipe",
  "frame": {"width": 640, "height": 360},
  "detections": [
    {"name": "杯子", "conf": 0.91,
     "box": [176, 318, 252, 396],
     "x": 21.4, "y": 7.8, "z": 6.5}
  ],
  "pose": {
    "landmarks": [[x, y, visibility], "... 共 17 个点"],
    "angle": 31.5,
    "status": "hunch"
  }
}
```

- `frame` 是**参考帧尺寸**；`box` / `landmarks` 用它的像素坐标。
  视觉跑 640×360、面板拉 1080p 时，面板会自动按比例缩放，上游不要改坐标。
- `pose.landmarks` 必须是 **COCO-17 顺序**（MediaPipe 需要做一次索引映射，见 `draw.py` 的 `COCO_EDGES`）。
- `box` 可省；没有像素框时只显示侧栏坐标，不会在画面上瞎画。
- `x/y/z` 是桌面坐标 cm，和固件 `pose` 同向；`z` 目前只展示，不参与联动。
- 数据超过 3 秒没更新，画面显示「视觉数据已过期」；不要让旧框看起来像新结果。

### 5.2 S02 代码里怎么接

最省事的方式是**同进程直接调 hub**，不经过 HTTP：

```python
# runtime.py 主循环 TODO(S02) 处
objs = self.detector.detect(frame)
self.ctx.set_objects(objs)
if self.panel is not None:
    self.panel.hub.set_overlay({
        "source": "yolo",
        "frame": {"width": frame.image.shape[1], "height": frame.image.shape[0]},
        "detections": [
            {"name": d.name, "conf": d.conf, "box": d.box,
             "x": d.x, "y": d.y, "z": d.z} for d in objs
        ],
        "pose": {"landmarks": pose_points, "angle": neck_angle,
                 "status": "hunch" if hunched else "upright"},
    })
```

如果 S02 跑在独立进程，就用 `POST /api/overlay`，字段完全一样。

> 注意：面板的「检测框/骨架」和 `ctx.set_objects()` 是两件事。
> 前者给人看，后者给大模型看；两个都要写，不能只写一个。

---

## 6. 合并到现有工程（重要）

面板代码本身只新增 `host/lamp_host/panel/`，但有 4 处**集成改动**。
如果直接把本目录的 `runtime.py` 覆盖过去，会丢掉 S03 的语音改造（`--voice-demo`、
`lamp_usb.py`、`arm_usb.py`、`paraformer.py` 等），所以请按下面手动合。

### 6.1 `runtime.py`：挂载面板

`__init__` 里加：

```python
import threading
...
self._utter_lock = threading.Lock()
```

`on_utterance` 整轮加锁（语音线程和 `/api/chat` 可能同时进来）：

```python
with self._utter_lock:
    self.ctx.note_utterance(text)
    plan = self.brain.handle(text, self.ctx.snapshot(text))
    if plan.reply:
        self.ctx.note_reply(plan.reply)
    self.execute(plan)
    return plan
```

把 `_start_panel` 替换成：

```python
def _start_panel(self) -> None:
    try:
        from .panel.app import start_panel
        self.panel = start_panel(self, self.cfg)
    except Exception as exc:
        self.panel = None
        print(f"[panel] 启动失败，跳过面板（其它功能不受影响）：{exc}")
```

`shutdown()` 最前面加：

```python
if self.panel is not None:
    try:
        self.panel.stop()
    except Exception:
        pass
    self.panel = None
```

### 6.2 `link/device_link.py`：加可重入锁

面板的状态轮询和主循环 `poll()`、语音/对话的命令会并发碰同一个 socket。
不加锁时，A 的 `OK` 哨兵会被 B 读走，`status` 这种多行应答尤其危险。

```python
import threading
...
self._lock = threading.RLock()          # __init__ 里

def _cmd(self, line, quiet=0.15, timeout=None):
    with self._lock:
        return self._cmd_locked(line, quiet=quiet, timeout=timeout)

def _cmd_locked(self, line, quiet=0.15, timeout=None):
    ...原有 _cmd 全部代码，缩进不动...

def poll(self, timeout=0.0):
    with self._lock:
        ...原有 poll 代码...

def close(self):
    with self._lock:
        self._t.close()
```

`RLock` 是必须的：`_cmd -> _emit -> 回调` 可能在同一线程里再查一次状态。

### 6.3 `config/settings.yaml`：面板配置

```yaml
panel:
  host: 0.0.0.0
  port: 8080
  fps: 10
  jpeg_quality: 70
  max_width: 960
  hud: true
  poll_interval_s: 1.0
  overlay_ttl_s: 3.0
  event_limit: 800
```

### 6.4 `video/source.py`：本地视频节流（可选）

只有用 mp4 代替摄像头演示时才需要。OpenCV 读本地文件会以几百 fps 跑完并占满 GIL，
把面板线程饿到 ~1fps。给 `RtspSource` 加：

```python
low = (url or "").lower()
self._is_file = bool(low) and not low.startswith(
    ("rtsp://", "http://", "https://", "udp://", "rtmp://"))
self._frame_interval = 0.0
...
self._frame_interval = (1.0 / fps) if (self._is_file and fps > 0) else 0.0
...
# 发布帧之后
if self._frame_interval:
    wait = self._frame_interval - (time.monotonic() - started)
    if wait > 0:
        self._stop.wait(wait)
```

真 RTSP 不受影响（`_is_file` 为 False）。

### 6.5 `requirements.txt`

```text
fastapi>=0.110
uvicorn>=0.29
websockets>=12.0     # uvicorn 默认不带 WS 实现，缺了 /ws 升不了级
Pillow>=10.0         # cv2.putText 不支持中文标签
httpx>=0.27          # 仅 TestClient 单测用
```

### 6.6 复制文件

```text
host/lamp_host/panel/       整个目录（含 static/）复制到现有工程
host/tests/test_panel.py    可选，建议一起复制
```

然后 `python -m unittest discover -s tests`，原有 106 条 + 面板 38 条应全绿。

---

## 7. 已知坑（都踩过）

1. **`websockets` 没装**：uvicorn 只报 `Unsupported upgrade request`，页面一直显示「轮询模式」。
   装 `websockets>=12` 后重启即可。
2. **浏览器关掉 MJPEG 时 Windows 打印 `ConnectionResetError`**：asyncio proactor 的已知现象，
   不影响运行；介意可以换 selector event loop 或忽略。
3. **`0.0.0.0` 无鉴权**：局域网内任何人都能按急停/动机械臂。演示时至少确认同网段可信；
   只需要本机看就改 `panel.host: 127.0.0.1`。
4. **`on_utterance` 是阻塞的**：面板已用 `run_in_threadpool`，但一次 LLM 最长 8s，
   页面上的「小灯正在想」是正常的，不要重复点发送。
5. **中文标签需要 Pillow + 系统字体**：Windows 用微软雅黑；Linux 装 `NotoSansCJK`，
   否则标签会变方块。
6. **检测框和骨架要用同一个参考帧**：`frame` 字段别写错，否则画面上的框会整体偏移。
7. **不要为了清晰度把 `stream_vision` 改成主码流**：视觉和面板会一起变重；
   面板默认用子码流 640×360，调试足够。

---

## 8. 验收清单

| 项 | 结果 |
|---|---|
| 浏览器看画面，延迟 < 1s | ✅ 同机 MJPEG，实测 ~9–10fps，25KB/帧 |
| 画面上有检测框、中文标签、坐标 | ✅ 需 S02 或 `demo_feed` 投递 |
| 有 17 点骨架、前倾角，驼背标红 | ✅ |
| 灯光滑条即时下发，设备状态回读一致 | ✅ 66/40 → `status` 回 66/40 |
| 位姿/点动/动作/模式/回零/急停 | ✅ 假设备 + HTTP 全链路验证 |
| 关节角显示 | ✅ 固件 `get` 回显 base/shoulder/elbow/wrist |
| 事件流集中展示、命令成功/失败标色 | ✅ EVT + 命令 + 工具结果 |
| 对话走 `on_utterance`，工具结果回填 | ✅ 本地 StubBrain 实测「亮一点」「点个头」 |
| 拔设备不崩、状态显示离线 | ✅ `ReconnectingTcpTransport` + 缓存 |
| 单测 | ✅ 144 条全绿（106 原有 + 38 面板） |

真机待验证：真实 RTSP 流、真实 ESP32 的 `status/get` 与 EVT、S02 正式检测结果、
灯光模块协议、1080p 下的带宽/CPU；现场联调步骤见 §2.7。
