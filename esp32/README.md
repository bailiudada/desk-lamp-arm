# 机械臂台灯 · 主控固件（ESP32）

ESP32-WROOM-32 主控固件，PlatformIO 工程，固件版本 `LampArm 0.4.0`。定位是执行器节点：负责运动控制、灯光控制、动作库、行为规则与串口/WiFi 双通道协议；视觉、语音识别和大模型运行在 PC 上位机。

- 入口：[`src/main.cpp`](src/main.cpp)
- 构建配置：[`platformio.ini`](platformio.ini)（`esp32dev` 硬件环境 + `native` 单元测试环境）
- 灯板固件：[`../esp32c3/LampSerial/LampSerial.ino`](../esp32c3/README.md)

仓库路径包含中文时，通过 [`tools/build_firmware.ps1`](../tools/build_firmware.ps1) 把 `esp32/` 同步到纯英文构建目录再编译/烧录（脚本默认 `BuildDir D:\Embedded\lianghua`，`-Upload -Port COMx` 烧录，`-Test` 跑 native 测试）。

---

## 1. 硬件与引脚（`src/BoardConfig.h`）

| 功能 | 引脚 / 参数 |
|---|---|
| 上位机 USB 串口 | UART0，115200（兼容 9600） |
| 总线舵机 | UART1：TX=12，RX=35，EN=14，115200；舵机 ID 2..6 |
| 补光灯 / 灯板 | UART2：TX=32，RX=33，9600 8N1 |
| I2C（备用） | SDA=17，SCL=16 |
| 板载 IO | 状态 LED=26，蜂鸣器=27，按键输入=36 |
| 网络 | TCP 8266；mDNS `lamp.local`；STA 配网或 AP 兜底（`LampArm-XXXX` / `lamp12345`） |
| 构建设定 | `AUTO_HOME_ON_BOOT=0`，`IDLE_TIMEOUT_MS=0`，默认 `LIGHT_DRIVER=UART` |

---

## 2. 目录结构

```
esp32/
├── platformio.ini
├── lib/core/                 纯 C++ 控制核心（不依赖 Arduino，可在 PC 上测试）
│   ├── Kinematics.*          正/逆运动学、硬限位、L4 参数
│   ├── JointMap.*            关节角 ↔ 舵机位置、方向、零点 trim
│   ├── MotionPlanner.*       协调运动规划、流式帧节拍（streamFrameDue）
│   ├── ActionLibrary.*       命名动作关键帧
│   ├── BehaviorRules.*       模式与事件联动状态机、空闲动作开关
│   └── LightPreset.h         灯光预设表
├── src/
│   ├── BoardConfig.h
│   ├── main.cpp              外设初始化、双通道输入、5ms 主循环
│   ├── hal/
│   │   ├── BusServo.*        总线舵机半双工协议（读/写位置）
│   │   └── LightDriver.*     灯光驱动抽象 + Null/I2C/Uart 实现
│   ├── app/
│   │   ├── LampApp.*         组合根：初始化顺序、事件/规则/动作/灯光调度
│   │   ├── ArmController.*   位姿/关节入口、逆解与限位、流式轨迹下发、sync
│   │   ├── LightController.* 渐变、预设、场景、呼吸、闪烁
│   │   ├── ActionRunner.*    动作关键帧非阻塞执行
│   │   ├── ConfigStore.*     NVS 配置
│   │   └── EventReporter.*   EVT 行输出
│   ├── comm/
│   │   ├── CommandService.*  二进制帧 + 文本命令解析、help/status、lightmode
│   │   ├── HostLink.*        字节流分包（帧/文本行）与解析
│   │   ├── FrameCodec.*      0x55 二进制帧编解码
│   │   └── NetLink.*         WiFi STA/AP、TCP 服务端、mDNS
├── test/test_core/test_main.cpp   Unity 测试（30 条）
├── tools/serial_cli.py        串口/TCP 交互调试
└── scripts/esp32_network_fix.py  PlatformIO 构建补丁（补充 Network 头路径）
```

分层：`lib/core` 不依赖硬件；`src/hal` 做外设适配；`src/app` 管业务状态；`src/comm` 管协议与网络。

---

## 3. 启动与运行流程

### 3.1 上电初始化（`main.cpp` + `LampApp::begin`）

1. `Serial`（USB 115200）与 `Serial1`（总线舵机 115200）初始化，IO 输出初始化。
2. 加载 NVS 配置（L4、trim、默认灯光、WiFi）。
3. 初始化灯光驱动：`UartLightDriver` 开启 UART2 9600 并发送一次亮度 0 帧。
4. 打开 2..6 号舵机力矩，读取舵机位置并 `sync` 对齐位姿；若首次同步失败则记录 `EVT fault ...`，主循环空闲时以 1 秒间隔低频重试（`kLateSyncGapMs`），成功后发 `EVT arm.synced`。
5. 启动网络（STA 或 AP 兜底 + TCP 8266 + mDNS）。
6. 输出横幅与命令帮助，进入主循环。

### 3.2 主循环（5ms 节拍）

- `HostInput` 分别消费 USB 串口与 TCP 字节流；帧与文本行共用 `CommandService`。
- `LampApp::update(now)`：运动/动作结算、到位事件、`LightController` 更新、`BehaviorRules` 状态机与联动。
- 运动采用绝对位置 + 流式下发：按 `tick_ms`（默认 20ms）节流发送关节帧（`streamFrameDue`），到达终点补发一帧。
- 空闲桌宠动作默认关闭（`BehaviorRules::idle_gestures_enabled_ = false`），可通过接口开启。
- 状态灯：运动中闪烁，空闲常亮。

### 3.3 一次事件联动链路

```
PC 发 event hunch 3（或 0x34 帧）
  → CommandService → LampApp::postEvent
    → BehaviorRules::tick（冷却判断：首次允许，冷却 60s）
      → 输出 action + light + say
        → LampApp：ActionRunner 播放 alert（关节角关键帧）
                   LightController 切 Alert、闪烁 2 次
                   EventReporter 发 EVT hunch / EVT say
                   EventReporter 发 EVT arm.done（动作播完）
```

---

## 4. 动作库与联动规则

### 4.1 动作表（`ActionLibrary`）

动作由关节角关键帧定义，每帧在软限位内执行；单测检查全部帧都在限位内。

| 名称 | 说明 | 灯光预设 |
|---|---|---|
| `home` | 回零点 | Neutral |
| `nod` | 点头应声（4 帧） | Keep |
| `shake` | 摇头否定（3 帧） | Keep |
| `look_l` / `look_r` / `look_c` | 左看 / 右看 / 回正 | Keep / Keep / Neutral |
| `alert` | 驼背提醒（抬臂照脸） | Alert → WarmMid |
| `greet` | 打招呼 | Neutral |
| `sigh` | 低头叹气 | Night |
| `sleep` | 收臂休眠 | Off |
| `breathe` | 呼吸待机（循环） | Night |
| `near` | 照桌面近处 | Focus |

### 4.2 模式与规则（`BehaviorRules`）

模式优先级：`Manual > Alert > Talk > Follow > Idle`。各模式含义：

| 模式 | 行为 |
|---|---|
| manual | 只接受显式命令，视觉/语音事件不触发自动动作 |
| idle | 空闲：灯光夜灯/呼吸待机（桌宠轮播默认关闭） |
| follow | 按 `object` / `lost` 事件自动照射或回正 |
| alert | 驼背提醒：`alert` 动作 + 警示灯，保持 30s 后自动回 Idle |
| talk | 语音对话模式：收到语音事件点头，`voiceend` 后恢复，保持 20s |

事件处理：

| 事件 | 条件 | 行为 |
|---|---|---|
| `hunch` | 冷却已过（首次不受限） | 播 `alert`、灯光 Alert→WarmMid、`EVT hunch` + `EVT say` |
| `hunch` | 60s 冷却期内 | 只把灯光调为 WarmMid，不再抬臂 |
| `posture` 恢复 | 处于 Alert | 播 `nod`、灯光 Neutral、`EVT say` |
| `object` | 处于 Follow | 世界坐标定点照射，灯光 Focus |
| `lost` | 处于 Follow | `look_c`，灯光 Neutral |
| `voice` / `voiceend` | 对应模式 | 点头/恢复，灯光 Neutral |

---

## 5. 坐标、运动学与安全

### 5.1 坐标系

- 固件使用世界系 W：原点在底座轴与肩轴交点（桌面之上 `h` cm），x 前、y 左、z 上，单位 cm。
- 上位机使用桌面系 D：z 比 W 低 `h`；换算只在上位机 `host/lamp_host/world.py` 完成，固件只接收 W 系。
- 俯仰 `pitch` 向下为负，范围 −90..0°；`base = atan2(y, x)`。

### 5.2 关节与连杆

| 关节 | 舵机 ID | 角度或位置范围 | 作用 |
|---|---|---|---|
| 底座 | 6 | −90 ~ 90 | 左右旋转 |
| 肩 | 5 | 0 ~ 180 | 0° 水平前伸，90° 竖直 |
| 肘 | 4 | −90 ~ 90 | 抬臂高度 |
| 腕俯仰 | 3 | −90 ~ 90 | 灯头俯仰 |
| 聚光 | 2 | 上位机总线位置 0–900 | 独立控制灯罩收缩 |

- 3–6 号舵机按 `position = 125 + angle × 750 / 180` 换算。改装后的 2 号舵机使用 `servo 2 POS T` 直接指定位置，每格约 0.24°。
- 连杆：`L1=2.89`、`L2=10.43`、`L3=8.90`、`L4=17.70`（cm）；`L4` 支持运行时 `cfg l4` 标定。
- 逆解为肘部向下分支，带可达性与关节限位检查；`pitch` 允许在可达范围内退让，响应中报告实际俯仰。
- 正解与逆解自洽（`FK(IK(pose)) == pose`）。

### 5.3 安全行为

- 关节硬限位与逆解不可达直接拒绝，返回对应 `ArmResult` 与 `ERR` 哨兵。
- `stop` 停止四轴运动，不能中止已经发送给 2 号舵机的独立调焦命令。`sync` 读取 3–6 号舵机位置，反解关节角并更新位姿。
- 上电后位姿未同步时拒绝运动（`pose_known` 标志）。
- 位姿为指令值，非闭环反馈；需要精确对准前先 `sync`。

---

## 6. 灯光系统

### 6.1 分层

- `LightDriver`（`hal/LightDriver.*`）：输出层。
  - `UartLightDriver` 通过 UART2（TX=32/RX=33，9600）向 ESP32-C3 灯板发送定长 7 字节帧。亮度范围为 0–200。
  - 备用 `I2cLightDriver` 使用 SDA=17/SCL=16，亮度范围保持 0–100。
  - `NullLightDriver`：无硬件时记录状态。
- `LightController`（`app/LightController.*`）：效果层。
  - 静态调光每 10 ms 最多变化 4 格，亮度从 0 到 200 的渐变约需 500 ms。离开场景时立即切换到指定静态值。
  - 预设：`LightPreset`（Off/Night/WarmLow/WarmMid/Neutral/Focus/Alert）。
  - 场景：`setScene(modeId, bri)` 直接下发场景帧；场景期间停止下发渐变帧，由灯板自己播放动画；收到 `setTarget`（如 `light`）时退出场景并立即补发静态帧。
  - `breath` 由灯板生成呼吸灯效，主控的 `flash` 以 110 ms 半周期闪烁用于提醒。

### 6.2 帧格式与命令

| 用途 | 帧（7 字节） | 校验 |
|---|---|---|
| 静态 | `A5 5A 04 01 BRI CCT SUM` | `(0x01 + BRI + CCT) & 0xFF` |
| 场景 | `A5 5A 04 02 MODE BRI SUM` | `(0x02 + MODE + BRI) & 0xFF` |

- `CCT` 0=最暖、100=最冷；灯板内部 `warmth = 100 - CCT`。
- 场景编号：0 white、1 warm、2 night、3 breath、4 rainbow、5 ocean、6 warning、7 sleep（与灯板 `kModes` 一致）。
- 命令：`light BRI CCT`（静态）、`lightmode NAME BRI`（场景）。
- `BRI` 用一个字节传递亮度原值，范围 0–200。亮度 0 关灯，`breath` 和 `rainbow` 开启时分别固定为 35 和 60。旧命令、快捷档、预设与表演保留原值，超过 200 的亮度指令会被拒绝。
- 主控 `status` 在 `light:` 行报告 `bri_max=200`。旧主控未提供 `bri_max` 时，上位机按 0–100 处理。这个标识只说明主控支持的范围。
- 升级时先烧录 ESP32-C3 灯板，再烧录 ESP32 主控，最后重启上位机。灯板 USB 仅用于烧录，禁止与外部 5V 并接。白光 200 档时 24 颗灯珠估算约需 1.13 A，建议灯板单独使用 5 V、至少 2 A 的稳压电源并与主控共地。详见[硬件与接线](../docs/硬件与接线.md)第七节。
- 灯板没有回执：`OK light` / `OK lightmode` 表示主控已接受并发出帧；`status` 中 `module=present` 仅表示驱动已启用。

---

## 7. 协议

### 7.1 传输

- 通道：USB 串口 115200 与 WiFi TCP 8266 共用同一解析器与输出广播。
- 文本行：UTF-8，`\n` 或 `\r\n` 结尾；每条命令执行完回 `OK <cmd>` 或 `ERR <cmd>`。
- 二进制帧：`0x55 0x55 LEN CMD PAYLOAD...`，`LEN = 载荷长度 + 2`。

### 7.2 文本命令

命令字小写。完整列表见 `CommandService::printHelp()`：

| 命令 | 说明 |
|---|---|
| `help` / `?` | 命令帮助 |
| `ver` / `version` | 固件版本、舵机、L4 |
| `status` | 全局状态（模式、位姿、灯光、网络、客户端数） |
| `pose X Y Z PITCH [T]` | 世界系绝对位姿运动（cm / 度 / 毫秒） |
| `joint B S E W [T]` | 四关节绝对角度（底座/肩/肘/腕俯仰） |
| `roll DEG [T]` | 旧版 2 号舵机角度映射，改装机调焦使用 `servo 2 POS T` |
| `servo 2 POS T` | 调节灯罩聚散，上位机允许位置 0–900，运动时长 200–5000 ms |
| `servo [ID POS [T]]` | 回读全部或单舵机位置直控（0..1000） |
| `scan [起ID] [止ID]` | 总线探测 |
| `get` / `diag` / `sync` | 位姿 / 自检 / 回读并同步 |
| `home [T]` / `stop` | 回零 / 立即停止 |
| `light BRI CCT` | UART 灯板亮度 0–200，色温 0–100，均为整数 |
| `lightmode NAME BRI` | 场景灯效（white/warm/night/breath/rainbow/ocean/warning/sleep），亮度 0 退出并关灯 |
| `actions` / `action NAME` | 动作表 / 播放动作 |
| `mode [NAME]` | 查询或设置模式 |
| `event TYPE [X Y Z]` | 投递事件（object/lost/hunch/posture/voice/voiceend） |
| `cfg` / `cfg l4 CM` / `cfg trim AXIS DEG` / `cfg save` / `cfg reset` | 标定参数 |
| `net` / `wifi SSID PASS` | 网络状态 / 配网 |

### 7.3 主动上报（`EVT`）

| 事件 | 参数 | 含义 |
|---|---|---|
| `EVT arm.arrived` | `x y z pitch` | 运动到位 |
| `EVT arm.done` | `action` | 动作正常播完 |
| `EVT arm.synced` | `x y z pitch` | 位姿已同步（上电自愈或手动 `sync`） |
| `EVT hunch` | `count` | 驼背提醒已触发 |
| `EVT mode` | `mode` | 模式切换 |
| `EVT say` | `text` | 规则层要求上位机播报的文本 |
| `EVT fault` | `code text` | 运动/动作/同步失败 |
| `EVT net` | `state` | 网络或客户端变化 |

### 7.4 二进制帧（兼容层）

| CMD | 功能 |
|---|---|
| `0x01` | 版本查询 |
| `0x03` | 多舵机脉宽 |
| `0x0C` | 复位 |
| `0x0D` | 读舵机位置 |
| `0x20` | 世界坐标绝对运动 |
| `0x21` | 查询位姿 |
| `0x22` | 关节角绝对运动 |
| `0x23` | 灯光设定，负载为亮度与色温各 1 字节，范围同 `light` |
| `0x24` | 立即停止 |
| `0x25` | 回读并同步位姿 |
| `0x30` / `0x31` | 播放动作 / 动作列表 |
| `0x32` / `0x33` | 设置模式 / 查询状态 |
| `0x34` | 投递事件 |
| `0x35` | 配置读写 |

应答为 `CMD | 0x80`，首字节状态码（0 OK / 1 ACCEPTED / 2 BUSY / 3 NOT_READY / 4 OUT_OF_REACH / 5 LIMIT_VIOLATION / 6 INVALID_ARG），次字节为逆解状态。

---

## 8. 参数持久化（NVS）

| 参数 | 键 | 说明 |
|---|---|---|
| 末端长度 L4 | `l4` | 换灯罩后必改 |
| 关节 trim / 方向 | `trim` / `dirs` | 装配零位与转向 |
| 默认亮度/色温 | `lbri` / `lcct` | 上电灯光初值 |
| WiFi | `ssid` / `pass` | STA 配网 |

不持久化当前位姿、模式与动作进度；上电以实际回读 `sync` 为准。

---

## 9. 标定流程

1. 确认舵机为总线型（上电长响），确认 1 号夹爪已拆除，总线只挂 2..6。
2. 用 `servo ID POS` 逐关节确认编号与方向；方向错在 `JointMap` 中改 `dir`，不改运动学公式。
3. 机械零位对齐后，用 `cfg trim <axis> <deg>` 写入零点偏差。
4. 量取腕轴到出光口距离，执行 `cfg l4 <cm>`。
5. 桌面九点验证位姿落点；必要时修正 `L4` 与 trim。
6. `cfg save` 写入 NVS。

---

## 10. 实现约定

- 绝对位姿指令带应答；`pitch` 超范围时在可达范围内退让并在应答中返回实际值。
- 正/逆运动学以 `FK(IK(pose)) == pose` 为准，L4 可运行时更新。
- 总线舵机读取时序：发送后立即拉低 EN，返回数据前可能含前导 `0x00`，解析时跳过。
- 运动流式下发按 `tick_ms` 节流，终点补发最后一帧，避免末端补冲。
- 上电后自动打开舵机力矩并尝试同步位姿，失败后在空闲时低频自愈重试。
- 空闲桌宠轮播默认关闭；`BehaviorRules` 提供开关接口。

---

## 11. 构建、测试与调试

```bash
# 在 esp32/ 目录
pio test -e native                        # 30 条核心逻辑单元测试
pio run -e esp32dev                       # 编译固件

# 仓库根目录（Windows PowerShell）
.\tools\build_firmware.ps1 -BuildDir "$env:TEMP\LampArmBuild"           # 同步并编译
.\tools\build_firmware.ps1 -Upload -Port COM10 -BuildDir "$env:TEMP\LampArmBuild"  # 烧录
.\tools\build_firmware.ps1 -Test                                        # native 测试
```

调试工具：

```bash
python tools/serial_cli.py COM10                 # USB 串口
python tools/serial_cli.py --tcp 192.168.1.23    # WiFi TCP
python tools/serial_cli.py --tcp 192.168.4.1     # AP 兜底
```

配网：串口发送 `wifi <SSID> <密码>` 后 `cfg save`。未配网或连接失败时自建热点 `LampArm-XXXX`（密码 `lamp12345`，控制地址 `192.168.4.1:8266`）。

---

## 12. 当前限制

- 位姿为指令推算值，非舵机闭环；堵转/丢帧后需 `sync`。
- 逆解只取肘部向下分支，部分本可由肘部向上到达的高位姿态会被判为不可达。
- 断电重启后不恢复运动状态，只做位姿同步与安全默认。
- 灯板无回传确认，`status` 的 `module=present` 仅表示驱动启用。
- L4 默认 `17.70 cm` 为原夹爪尖端值，灯罩实际长度需实测后 `cfg l4` 更新。
- TCP 与 USB 共用解析器，多个客户端同时高频发命令会交错，调试时择一。
