# 本机 USB 联合控制台

按[上位机说明](../../README.md#s03-本轮演示)准备环境后，在资源管理器双击项目根目录的「打开联合测试.cmd」。也可从 `host` 使用虚拟环境运行 `python -m lamp_host.panel`。默认检查灯板 COM7 和机械臂 COM8，必要时可用 `--lamp-port` 和 `--arm-port` 指定串口。

- 方向键支持升降、左转右转和四个斜向。升降每步 1 cm，转向和灯头俯仰每步 3°。单说「机械臂旋转一下」默认左转一小步。
- 八种灯效和亮度均可点按。选中呼吸模式时可切换模式或关灯，亮度由灯效自己控制。
- 点击「开始聆听」接入阿里云百炼。可说「请让机械臂朝左上方抬一点，照着桌角」或「台灯换暖光，亮度调到三成」。网络暂时中断时自动重连，跨设备的合并命令分开说。
- 「操作回执」区显示灯板确认、机械臂运动回读或失败原因。退出按钮释放串口和麦克风。

页面只在本机监听。语音从 `DASHSCOPE_API_KEY` 或本机已保存的加密密钥读取凭据。

## 原 S04 网络调试面板约定

网络调试面板的接口约定保留在下方。`runtime._start_panel()` 目前只打印提示。

## 面板要解决的问题

演示时最怕"黑盒"：臂动了但不知道为什么动，灯变了但不知道谁让它变的。面板的唯一职责是
**让人看见链路在干什么**，不是做一个好看的 UI。

## 必须有的四块

| 区域 | 数据来源 | 说明 |
|---|---|---|
| 实时画面 | `rt.video`（已有单路解码） | 画面上叠加检测框，看得见"视觉看到了什么" |
| 状态条 | `rt.link.status()` + `rt.ctx.state` | 模式、姿态、灯光、灯头位姿、在线与否 |
| 事件流 | `rt.link.subscribe(cb)` | `EVT arm.arrived` / `hunch` / `fault` 逐条往下滚 |
| 对话框 | `rt.on_utterance(text)` | 敲一句话就能控制，不依赖麦克风 |

## 建议的接口

```python
# panel/app.py
from fastapi import FastAPI, WebSocket
app = FastAPI()

@app.get("/state")            # -> rt.ctx.state.to_line() + link.status()
@app.post("/chat")            # body {"text": "..."} -> rt.on_utterance(text) -> Plan
@app.post("/cmd")             # body {"line": "light 60 40"} -> link._cmd(line)，调试用
@app.websocket("/ws")         # 推帧（JPEG）+ 推事件（JSON），一条连接两种消息
```

启动方式（`runtime._start_panel()` 里调）：

```python
uvicorn.run(app, host=cfg["panel"]["host"], port=cfg["panel"]["port"], log_level="warning")
```

## 三个坑，先看再写

1. **不要在面板里再开一路 RTSP。** `video/source.py` 已经是单路解码多消费者，
   `rt.video.subscribe()` 就能拿到帧。开两路会让摄像头带宽和 CPU 都翻倍。
   如果确实需要主码流清晰度，改 `settings.yaml` 的 `camera.stream_panel` 单独开一路，
   但要清楚这是**用带宽换清晰度**，并且视觉仍然必须用子码流。
2. **推帧要限速。** 25fps 的 JPEG 通过 WebSocket 推给浏览器会吃掉不少 CPU。
   面板 8~10fps 足够看，用 `cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, 70])`，
   并且**只推最新帧**，积压就丢——和 `RtspSource` 的策略保持一致。
3. **`on_utterance` 是同步阻塞的。** 它内部会走一次 LLM 调用（最长 8s）。
   在 FastAPI 的 `async def` 里直接调会阻塞整个事件循环，必须 `await run_in_threadpool(...)`。

## 验收标准

- [ ] 浏览器能看到画面，延迟 < 1s
- [ ] 敲"亮一点"，灯真的变亮，事件流里出现 `EVT ...`
- [ ] 拔掉 ESP32 网线，状态条显示离线，面板不崩、不刷屏
- [ ] 断网时对话框仍可用（走 `StubBrain` 降级），只是回答变"这个我还不会"
