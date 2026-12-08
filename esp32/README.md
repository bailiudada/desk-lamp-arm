# 机械臂台灯 · 主控固件

ESP32 端的完整控制固件。定位是**执行器节点**：负责"动"和"亮"，不做视觉推理。

本目录是项目机械臂主控 `LampArm v0.4.0` 的可编译源码。入口是 [`src/main.cpp`](src/main.cpp)，
板卡与构建配置见 [`platformio.ini`](platformio.ini)。S03 现场记录中的机械臂当时运行 `LampArm 0.2.0`。
S03 的独立 ESP32-C3 圆环灯板使用 [`esp32c3/`](../esp32c3/README.md) 下的 `LampSerial`。

如果仓库路径包含中文，请在仓库根目录运行 `.\tools\build_firmware.ps1 -BuildDir <纯英文专用构建目录>`。
该脚本把源码同步到构建目录再编译，避免 Xtensa 链接器的 `cannot open map file` 错误。

- 视觉：独立 IPC 相机 + PC 取流推理，结果以事件形式下发
- 语音：云端 ASR/TTS，意图在 PC 侧解析，同样以事件下发
- 大模型/上下文：PC 侧
- 本固件：运动控制、灯光控制、动作库、联动规则、串口 + 局域网双通道

参考实现：`LeArm_ESP32_Arduino_factory260515`（幻尔出厂源码）。本工程在其控制逻辑上重写分层，
保留协议与舵机映射兼容。

---

## 一、快速开始

```bash
pio run -e esp32dev                 # 编译
pio run -e esp32dev -t upload       # 烧录（COM 口按实际改）
pio test -e native                  # 28 个单元测试，不需要硬件
```

**串口调试**（最省事，直接发文本命令，不用拼二进制帧）：

```bash
python tools/serial_cli.py COM10
> status
> actions
> action alert
> mode follow
> event object 20 0 0
```

**网络调试**（同一套命令，走 WiFi）：

```bash
python tools/serial_cli.py --tcp 192.168.1.23      # STA 模式，IP 从上电日志看
python tools/serial_cli.py --tcp 192.168.4.1       # AP 兜底模式
```

首次配网（串口发一次即可，存 Flash）：

```
wifi 实验室WiFi 密码12345678
cfg save
```

没配过网 / 连不上路由时，固件会自己开热点 `LampArm-XXXX`，密码 `lamp12345`，
连上后 `192.168.4.1:8266` 就是控制端口。**演示现场没有路由也不会崩。**

---

## 二、目录结构

```
lianghua/
├── lib/core/                 纯 C++，不依赖 Arduino，PC 上可测
│   ├── Kinematics            正/逆运动学、关节限位、L4 运行时可标定
│   ├── JointMap              关节角 <-> 舵机位置
│   ├── MotionPlanner         速度/加速度限值下的协调运动规划
│   ├── LightPreset           灯光预设表（语义 -> 亮度/色温）
│   ├── ActionLibrary         命名动作库（关键帧序列）
│   └── BehaviorRules         行为状态机 + 联动规则
├── src/
│   ├── BoardConfig.h         引脚、串口、网络端口、编译开关
│   ├── hal/BusServo          总线舵机协议（Lobot / LX-16A）
│   ├── hal/LightDriver       调光模块抽象（UART 模块 / I2C / 空实现）
│   ├── app/ArmController     世界坐标 / 关节角双入口，限位校验、轨迹下发
│   ├── app/LightController   平滑渐变、呼吸、提醒闪烁
│   ├── app/ActionRunner      动作关键帧的非阻塞执行器
│   ├── app/ConfigStore       NVS 参数持久化
│   ├── app/EventReporter     主动上报 EVT 行（格式只在这一处定义）
│   ├── app/LampApp           组合根：唯一知道业务的地方
│   ├── comm/FrameCodec       0x55 帧编解码
│   ├── comm/HostLink         字节流分流 + 双通道应答广播
│   ├── comm/NetLink          WiFi STA/AP + TCP 服务端
│   └── comm/CommandService   命令解析（二进制帧 + 文本行）
├── test/test_core/           28 个单元测试
├── tools/serial_cli.py       串口 / TCP 调试工具
└── scripts/                  PlatformIO 构建补丁
```

分层原则：**上层不碰寄存器，底层不碰业务**。`lib/core` 里没有一行 Arduino 代码，
所以能被 PC 上的测试直接调用；`src/` 只做硬件适配与协议搬运。

---

## 三、软件框架

### 分层与调用方向

```
        串口(USB) ──┐                    ┌── 串口
                     ├─> HostInput ─> CommandService ─> TeePrint ─┤
        TCP(8266) ──┘     解析            协议              └── TCP 广播
                                              │
                                              ▼
                                          LampApp            ← 唯一有业务语义的一层
                     ┌────────┬────────┬────────┴───────┬──────────┬─────────────┐
                     ▼        ▼        ▼                ▼          ▼             ▼
              ArmController  Light  ActionRunner  BehaviorRules  ConfigStore  EventReporter
                     │      Controller     │              │
                     ▼          │          │              │ 决策：动作/灯光/播报
               JointMap         │          └──────────────┘
                     │          ▼
                 BusServo   LightDriver
                     │          │
              Serial1 115200  UART2 模块
```

### 为什么要多加这两层

原先把"谁动、动多少"和"什么时候动、动完说什么"混在一起，改一个联动规则要在协议层里翻半天。
现在分成两半：

- **ArmController / LightController**：只回答"怎么动"，不含任何场景语义
- **BehaviorRules**：只回答"什么时候动、动成什么样"，不碰舵机

好处是可测。`BehaviorRules` 是纯 C++，驼背冷却、模式优先级、超时回落这些逻辑
在 PC 上一秒跑完；靠实机试，一分钟只能验一次，还容易把手臂撞到桌子。

### 一次视觉联动的完整链路

```
PC 推理出"人驼背了"
   └─ TCP 0x34 事件帧 (Hunchback)
        └─ CommandService::onPostEvent
             └─ LampApp::postEvent
                  └─ BehaviorRules::handle
                       ├─ 冷却未过 → 只调暖光（WarmMid），不抬臂
                       └─ 冷却已过 → 输出 { action="alert", light=Alert, say="坐直一点…" }
                            └─ LampApp::applyRuleOutput
                                 ├─ LightController 切 Alert（渐变 250ms）
                                 ├─ LightController 闪 2 下
                                 ├─ ActionRunner 播 alert（3 帧关键帧）
                                 └─ TeePrint 输出 [say] 给 PC 做 TTS
```

---

## 四、动作库

动作**用关节角描述**，不用世界坐标：桌宠小动作没有"照哪一点"的语义，
而世界坐标要过逆解，在可达空间边缘会因为标定误差播不出来。关节角一定在限位内。

| 名字 | 说明 | 帧数 | 灯光 |
|---|---|---|---|
| `home` | 回零点 | 1 | 中性 |
| `nod` | 点头应声 | 4 | 不变 |
| `shake` | 摇头否定 | 3 | 不变 |
| `look_l` / `look_r` / `look_c` | 左看 / 右看 / 回正 | 1 | 不变 |
| `alert` | 驼背提醒（抬臂照脸） | 3 | Alert → 暖光 |
| `greet` | 打招呼 | 2 | 中性 |
| `sigh` | 低头叹气 | 1 | 夜灯 |
| `sleep` | 收臂休眠 | 1 | 关灯 |
| `breathe` | 呼吸待机（循环） | 2 | 夜灯 |
| `near` | 照桌面近处 | 1 | 专注冷白 |

单测会检查**每一帧都落在软限位内**，加动作时忘了限位会直接测试失败。

---

## 五、联动规则

| 事件 | 条件 | 动作 | 灯光 | 播报 |
|---|---|---|---|---|
| 驼背 | 冷却已过（首次不受限） | `alert` | Alert → 暖光 | "坐直一点，我把光调暖了" |
| 驼背 | 冷却期内（60s） | — | 暖光中亮 | — |
| 姿态恢复 | 处于 Alert | `nod` | 中性 | "这样就对了" |
| 看到物品 | 处于 Follow | 定点照射（世界坐标） | 专注冷白 | — |
| 物品丢失 | 处于 Follow | `look_c` | 中性 | — |
| 语音意图 | 任意非 Manual | `nod` | 中性 | 由 PC 负责 |
| 语音结束 | 处于 Talk | — | 中性 | — |
| 长时间空闲 | Idle 且手臂空闲 | 轮播桌宠动作 | 夜灯 | — |

模式优先级：`Manual > Alert > Talk > Follow > Idle`。

- **Manual 下视觉事件全部忽略**：标定和演示时必须能按住它，否则手臂会被识别结果带着跑
- Alert 保持 30s 无新事件自动回 Idle；Talk 保持 20s
- 驼背冷却 60s，避免 30fps 的视觉流把动作刷成抽搐

---

## 六、坐标与关节约定

### 世界坐标

原点在底座旋转轴与肩关节轴交点，**单位 cm**：

- `x` 水平面前方，`y` 水平面左方，`z` 高度
- `pitch` 光轴俯仰角，**向下为负**，`-90` 表示垂直照桌面
- 底座转角 `base = atan2(y, x)`

### 关节与舵机

**1 号夹爪舵机已物理拆除**（末端换成补光灯），总线只挂 2..6：

| 关节 | 舵机 ID | 角度范围 | 台灯中的作用 |
|---|---|---|---|
| 底座 | 6 | −90 ~ 90 | 左右指哪照哪 |
| 肩 | 5 | 0 ~ 180 | 0° = 水平前伸，90° = 竖直向上 |
| 肘 | 4 | −90 ~ 90 | 抬臂高度 |
| 腕俯仰 | 3 | −90 ~ 90 | **灯头俯仰（补光指向主关节）** |
| 腕转 | 2 | −90 ~ 90 | 灯头自转 |

换算：`position = 125 + angle × 750/180`。

### 连杆参数

`L1=2.89 / L2=10.43 / L3=8.90 / L4=17.70`（cm）。
**L4 是"腕轴 → 出光口"的距离，换灯罩后必须重标**，否则可达空间判断整套是错的：

```
cfg l4 18.6      # 量出来的实际值
cfg save
```

改完立即生效，不用重烧固件。

---

## 七、协议

帧：`0x55 0x55 LEN CMD PAYLOAD...`，`LEN = 载荷长度 + 2`，无校验和（与厂家一致）。

| CMD | 名称 | 方向 | 载荷 |
|---|---|---|---|
| 0x01 | 版本查询 | ↑↓ | 回 `[1, 舵机类型, 主版本]` |
| 0x03 | 多舵机脉宽 | ↑ | `count, time(u16), count×(id, pos(u16))` |
| 0x0C | 复位 | ↑ | 回状态 |
| 0x0D | 读舵机位置 | ↑↓ | 回 `5×(id, pos(u16))`，id = 2..6 |
| 0x20 | 世界坐标绝对运动 | ↑ | `x,y,z,pitch` 各 i16（0.1）+ `time(u16)` |
| 0x21 | 查询位姿 | ↑↓ | 回 状态 + 位姿 4×i16 + 关节 4×i16 + 逆解 |
| 0x22 | 关节角绝对运动 | ↑ | 4×i16（0.1°）+ `time(u16)` |
| 0x23 | 灯光设定 | ↑ | `brightness, cct` |
| 0x24 | 立即停止 | ↑ | 回读实测位置后保持 |
| 0x25 | 回读并同步位姿 | ↑ | 回状态 |
| **0x30** | **播放动作** | ↑ | `action_index` |
| **0x31** | **动作列表** | ↑↓ | 回 `[总数, 总数×(下标, 名字[9]+NUL)]` |
| **0x32** | **设置模式** | ↑ | `mode`（0 manual / 1 idle / 2 follow / 3 alert / 4 talk） |
| **0x33** | **查询状态** | ↑↓ | 回 14 字节：arm, mode, action_busy, bri, cct, pose_known, net, clients, ip[4], alert_count(u16) |
| **0x34** | **投递事件** | ↑ | `type, x,y,z 各 i16(0.1)`；type: 1 物体 / 2 丢失 / 3 驼背 / 4 姿态恢复 / 5 语音 / 6 语音结束 |
| **0x35** | **配置** | ↑ | `sub`：0 读 / 1 设 L4(i16, 0.01cm) / 2 设 trim(axis, i16 0.1°) / 3 存 / 4 恢复默认 |

应答：`CMD | 0x80`，载荷首字节为状态码（0 OK / 1 ACCEPTED / 2 BUSY / 3 NOT_READY /
4 OUT_OF_REACH / 5 LIMIT_VIOLATION / 6 INVALID_ARG），次字节为逆解状态。

### 文本命令

串口与 TCP 都接受纯文本行，应答也是纯文本，不用拼帧。
**命令字全小写**（大写 `U` = 0x55 会被当帧头）。

| 命令 | 说明 |
|---|---|
| `help` / `ver` / `status` | 命令表 / 版本 / 全局状态 |
| `pose X Y Z PITCH [T]` | 世界坐标运动 |
| `joint B S E W [T]` | 关节角运动 |
| `roll DEG` | 灯头自转 |
| `servo` / `servo ID POS [T]` | 回读 / 单舵机直控 |
| `scan [起] [止]` | 探测总线并打印原始回包 |
| `get` / `diag` / `sync` | 位姿 / 自检 / 回读对齐 |
| `home [T]` / `stop` | 回零 / 立即停 |
| `light BRI CCT` | 亮度 / 色温 |
| `actions` / `action NAME` | 动作表 / 播动作 |
| `mode [NAME]` | 查 / 设模式 |
| `event TYPE [X Y Z]` | 投递事件 |
| `cfg` / `cfg l4 CM` / `cfg trim AXIS DEG` / `cfg save` / `cfg reset` | 标定参数 |
| `net` / `wifi SSID PASS` | 网络状态 / 改账号 |

**哨兵行**：每条文本命令执行完，末尾固定补一行 `OK <命令>`；走了失败分支则是
`ERR <命令>`。上位机收到这一行就知道应答收齐了，不用再靠"静默 150ms"去猜。
二进制帧自带长度，不需要哨兵。

### 主动上报 `EVT`

命令-应答只能回答"你让我做的做完了吗"，回答不了"你没问但我该告诉你"。所以固件在
状态**真正发生变化**时主动推一行（不做周期心跳，心跳请查 `status`）：

| 事件 | 含义 |
|---|---|
| `EVT arm.arrived <x> <y> <z> <pitch>` | 一次运动到位 |
| `EVT arm.done <action_name>` | 一个命名动作整段播完 |
| `EVT hunch <count>` | 驼背提醒已触发，count 为本次上电累计次数 |
| `EVT mode <mode>` | 模式切换（含规则层自动切换） |
| `EVT say <text>` | 规则层要求上位机 TTS 播报的句子 |
| `EVT fault <code> <text>` | 运动/动作失败，code 为 ArmResult |
| `EVT net <state>` | WiFi 状态或客户端数变化 |

事件和普通应答走同一个出口（串口 + 所有 TCP 客户端），所以 `nc` 里也看得到。
实现集中在 `src/app/EventReporter`，格式只在这一处定义。

### 地址发现

网络起来后固件注册 mDNS，上位机可以直接连 `lamp.local:8266`，不必把 DHCP 分配的
地址写死——路由器重启换 IP 是常态。Windows 需要 Bonjour（装了 iTunes 或
`bonjour` 服务即有）；连不上就退回用 IP。

---

## 八、补光灯

驱动层是抽象（`hal/LightDriver`），当前实现是**外购串口调光模块**：

- 接线：模块 RX/TX 接 ESP32 **GPIO33 / GPIO32**，波特率 9600，共地
- 帧格式（占位，拿到手册改 `UartLightDriver::encode()` 一处）：
  `A5 5A 04 01 BRI CCT SUM`，`SUM = (0x01+BRI+CCT) & 0xFF`
- 模块无回包，"在不在"只能靠肉眼；`status` 里会显示 `module=present/NOT CONNECTED`

**协议不明时先用 `raw` 试**：`raw A5 5A 04 01 32 32 65`，看灯有没有反应，
试通了再回来改 `encode()`。若模块其实是 0-10V / PWM 输入的恒流板，
换一个 LEDC 两路的 `PwmLightDriver` 即可，上层不用动。

效果层（渐变 250ms / 呼吸 ±14% / 提醒闪 2 下）在 `LightController`，与模块无关。

---

## 九、标定流程

1. **确认舵机类型**：上电短响 = PWM，长响 = 总线（本工程按总线写）
2. **单关节点动**：`servo ID POS` 逐个确认编号与物理关节
3. **定方向**：转向相反改 `ArmConfig::map` 的 `dir = -1`，**不要改运动学**
4. **定零位**：摆到机械零点，读位置反算角度，填 `trim`：`cfg trim base 1.5`
5. **标 L4**：量腕轴到出光口距离，`cfg l4 XX.X`
6. **验证指向**：桌面标 3×3 九点，逐点发 `0x20`，量落点偏差
7. `cfg save` 存 Flash

---

## 十、参数持久化（NVS）

| 项 | 键 | 说明 |
|---|---|---|
| L4 | `l4` | 换灯罩必改 |
| 关节 trim / dir | `trim` / `dirs` | 装配误差与方向 |
| 灯默认亮度/色温 | `lbri` / `lcct` | 上电恢复上次的值 |
| WiFi 账号 | `ssid` / `pass` | 现场改网 |

**不保存**当前位姿、模式、动作进度——恢复"上次的位姿"比回零点更危险，
手臂可能已经被人掰动过。

---

## 十一、与厂家源码的差异

### 1. 正解公式是错的（已修正）

厂家 `fkine()` 的 L4 项写成 `cos(theta3 + theta3 + theta4)`，应为 `theta2 + theta3 + theta4`。
证据是它自己的 `ikine()` 里 `theta4 = alpha - theta2 - theta3`。因为控制链路从不调用 `fkine()`，
这个 bug 一直没暴露。本工程统一按 `ikine()` 的定义，`FK(IK(pose)) == pose` 可精确往返。

### 2. 坐标指令是增量的（已改为绝对）

厂家 `APP_COORDINATE_SET` 收三个 `int8` 各 /10 累加到固件内部 `pose`，pitch 写死 −30。
一旦某步无解（只蜂鸣、串口无回包），固件和上位机就永久错位。本工程用 `0x20` 绝对位姿 + ack。

### 3. pitch 是"偏好"不是"命令"（保留行为，但显式回报）

厂家 `set_pitch_range()` 从请求角向 `[-90,0]` 两端逐度扫描，命中即用——你给的角度不一定被满足。
补光灯的光轴就是照明方向，退让等于照歪，所以应答里带回**实际达成角度**，
`allow_pitch_relax = false` 时可改为硬约束直接拒绝。

### 4. 无到位反馈（补了回读）

厂家只有 `0x0D` 返回 0–1000 裸值。本工程 `0x25` 回读五只舵机并反解关节角，消除软位姿漂移。

### 5. 回读时序与厂家不同（本板实测）

厂家是"发完 → 500µs → EN 拉低 → 5ms → 收"，在本板收不到任何回包。
必须**发完立刻把 EN 拉低**，舵机才开始回；回包前面还固定多一个 `0x00` 毛刺。

---

## 十二、已知限制

- **软位姿是指令值不是实测值**：总线舵机开环下发，堵转/丢帧会跑偏，精确闭环前先 `sync`
- **直发模式加速度不可控**：`enable_streaming = true` 可平滑起停，代价是总线占用升高
- **逆解只有肘部向下一个分支**：某些高位姿态本可"肘部向上"抵达，当前判为不可达
- **断电后手臂因重力下垂**：靠 `pose_known_` 标志避免"以为在原点所以不动"
- **TCP 通道串口与网络共用同一个解析器**：两个上位机同时发帧会互相打断，调试时择一
- **Flash 占用 73.7%**：WiFi 栈占大头，后续加 OTA 需要调整分区表

---

## 十三、后续

| 模块 | 状态 |
|---|---|
| 灯光驱动 | 接口 + 串口实现完成，协议待模块手册确认 |
| 局域网通信 | 完成（STA + AP 兜底 + TCP 双通道） |
| 联动规则 | 完成（驼背/姿态/物品/语音四类事件） |
| 桌宠行为 | 完成（呼吸 + 空闲轮播） |
| 动作组回放（厂家 W25Q64） | 不做，台灯场景用命名动作足够 |
| OTA | 未做 |
