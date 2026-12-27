# 台灯控制面板

通过 [启动台灯.cmd](../../../启动台灯.cmd) 启动。选 1 使用完整功能，选 2 手动调试真机，选 3 离线预览。默认电脑地址为 http://127.0.0.1:8080/ 。

## 页面与数据流

- `/` 提供设备状态、动作控制、对话、视觉和日志。只有全功能模式启用语音和云端对话。
- `/viewer/` 挂载 [3D 调试台](../../tools/arm_viewer/README.md)，通过主面板共用设备连接。
- `/show` 用于在电脑上选择网卡、配对手机和关闭遥控。手机使用此页生成的局域网地址及四位配对码。
- `show.py` 处理手机命令和简短提醒。`performances.py` 执行开场及其他多段表演，按阶段调度动作、聚光、灯光和播报。
- 视觉进程写入 `runs/state.json` 和 `runs/frame.jpg`。`video.py` 读取最新画面，`draw.py` 负责叠加。`state.py` 轮询主控，`hub.py` 维护事件和日志。
- `tests/fake_device.py` 提供测试用内存主控，不监听端口。

## 常用接口

面板请求需要通过主面板访问校验。带令牌的页面、日志和二维码请避免公开展示。

| 方法 | 路径 | 说明 |
|---|---|---|
| GET | `/` | 单页界面 |
| GET | `/api/state` | 设备 + 世界状态 + 视频 + 大脑 + 语音 + 面板统计 |
| GET | `/api/events?after=&limit=` | 事件环，断线补拉 |
| GET | `/api/logs.txt` | 下载面板日志 |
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
| POST | `/api/overlay` | S02 投递检测框/骨架 |
| POST | `/api/brain/reset` | 清除最近一次决策错误状态 |
| GET | `/api/health` · `/api/docs` | 健康检查 / OpenAPI |
| GET | `/stream.mjpg` · `/snapshot.jpg` | MJPEG / 当前帧 |
| WS | `/ws` | 服务端推：`hello` / `state`（2Hz）/ `event` |
