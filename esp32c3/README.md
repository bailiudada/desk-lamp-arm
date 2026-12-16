# ESP32-C3 圆环灯板固件

[`LampSerial/LampSerial.ino`](LampSerial/LampSerial.ino) 是 ESP32-C3 灯板的 Arduino 固件：驱动 24 颗 NeoPixel 圆环灯珠，提供静态亮度/色温混光与 8 种场景灯效，接收机械臂主控 UART 帧控制，同时保留 USB 串口调试协议。

## 1. 硬件与引脚

| 功能 | 引脚 / 参数 |
|---|---|
| NeoPixel 灯环 | GPIO3，24 颗，GRB + 800kHz；单通道上限 50/255 |
| 外部按键 | GPIO1，低有效，25ms 消抖；按键循环本地预设 |
| BOOT 按键 | GPIO9，低有效；同样循环本地预设 |
| 主控 UART | UART1：RX=GPIO6，TX=GPIO7，**9600 8N1** |
| USB 调试 | USB CDC，`Serial` 115200 |
| 供电 | 正式运行从机械臂侧 5V/GND 或外部 5V 共地供电；USB 仅用于烧录/调试 |

与机械臂主控接线：

| 机械臂主控 ESP32 | 灯板 ESP32-C3 | 说明 |
|---|---|---|
| `PA4` / GPIO32，UART2 TX | `J4 IO6`，UART1 RX | 主控 → 灯板控制帧 |
| `PA5` / GPIO33，UART2 RX | `J4 IO7`，UART1 TX | 备用，当前固件不发送回执 |
| 5V | J4 5V | 最终不插 USB 时供电（注意电流余量） |
| GND | J4 GND | 必须共地 |

不要同时从 USB 与主控/外部 5V 给 5V 引脚供电；烧录灯板时先断开外部 5V。

## 2. 软件结构

`LampSerial.ino` 由以下部分组成：

### 2.1 灯效定义

- `Rgb`：单颗灯珠 RGB 值。
- `LampMode`：模式名、`warmth`（0 白光 ~ 100 暖光）、`fixedBrightness`（非 0 表示固定亮度）、调色板、颜色数、周期 `cycleMs`（0 为静态色）、`spreadAroundRing`（是否按灯环相位铺开）。
- `kModes[]`：8 种模式的参数表（见第 4 节）。
- `LampState`：当前亮度、暖度、模式指针（`nullptr` 表示静态混光）。
- `kPresets[]`：本地按键循环的 4 档 `{亮度, 暖度, 模式}`：0% / 38% 冷白 / 100% 冷白 / 20% 暖光。

### 2.2 混光与渲染

- `scaleChannel(white, warm)`：`mixed = white*(100-warmth)+warm*warmth`，再乘 `brightness/100`；静态模式固定基础色 `(50,50) / (50,22) / (47,6)`。
- `sceneColor(elapsed)`：按 `cycleMs` 对调色板做余弦缓动插值并乘亮度；亮度极低时保证有最小可见色。
- `showLamp(now)`：静态模式整环 `fill` 混光色；场景模式按 `spreadAroundRing` 决定整环同色或沿灯环相位偏移逐像素渲染；记录 `sceneFrameAt`。
- 主循环每 25ms（`kSceneFrameMs`）刷新动态场景；静态模式不重刷。

### 2.3 输入解析

- **UART 控制帧**（`pollArmLight`）：7 字节固定长度状态机，解析 `A5 5A 04 CMD A1 A2 SUM`，校验和通过后调用 `applyArmLight` 或 `applyArmMode`。
- **USB 文本命令**（`handleLine`）：按行解析 `GET` / `MODE` / `SET`，见第 5 节。
- **本地按键**：`ActiveLowInput` 25ms 消抖，按下一次切换下一档 `kPresets`。

### 2.4 初始化

`setup()`：初始化按键、NeoPixel、`showLamp()`、USB `Serial.begin(115200)`、`armSerial.begin(9600, SERIAL_8N1, 6, 7)`。`loop()`：处理按键、动态场景刷新、UART 帧解析、USB 行解析，末尾 `delay(1)`。

## 3. UART 控制帧（主控 → 灯板）

帧格式：`A5 5A 04 CMD A1 A2 SUM`，`SUM = (CMD + A1 + A2) & 0xFF`。解析器对帧头/长度/命令字/取值/校验做检查，错误字节会重置状态机等待下一个 `0xA5`。

| 命令 | CMD | A1 | A2 | 行为 |
|---|---|---|---|---|
| 静态亮度/色温 | `0x01` | `BRI` 0..100 | `CCT` 0..100 | `warmth = 100 - CCT`；设置静态混光状态并立即刷新 |
| 场景灯效 | `0x02` | `MODE` 0..7 | `BRI` 0..100 | 选择 `kModes[MODE]`；固定亮度模式使用 `fixedBrightness`，否则使用 `BRI`；记录 `sceneStartedAt` 并立即刷新 |

说明：

- 静态命令重复相同亮度/暖度时不重绘。
- 场景命令在相同模式/亮度下不重绘；固定亮度模式（breath/rainbow）忽略传入亮度。
- 场景动画由灯板本地计时刷新，主控场景期间不再发送亮度帧。
- 当前 UART 为单向控制，灯板不回 ACK。

## 4. 场景灯效表

| MODE | 名称 | warmth | 固定亮度 | 调色板/周期 | 说明 |
|---:|---|---:|---:|---|---|
| 0 | `white` | 0 | 0 | 单色 (50,50,50) | 冷白/白光 |
| 1 | `warm` | 100 | 0 | 单色 (50,22,6) | 暖光 |
| 2 | `night` | 100 | 0 | 单色 (26,7,0) | 低亮度夜灯 |
| 3 | `breath` | 100 | 35 | 2 色，3600ms | 暖光呼吸渐亮渐暗 |
| 4 | `rainbow` | 0 | 60 | 12 色，21600ms | 多色呼吸轮换 |
| 5 | `ocean` | 0 | 0 | 3 色，9000ms，沿灯环铺开 | 蓝青渐变流动 |
| 6 | `warning` | 0 | 0 | 2 色，2600ms | 红色警示脉动 |
| 7 | `sleep` | 0 | 0 | 3 色，18000ms | 蓝紫/暖紫渐变 |

## 5. USB 调试文本协议（115200，行尾 `\n`）

| 命令 | 响应 | 行为 |
|---|---|---|
| `GET` | `LAMP STATE <brightness> <warmth>` | 返回当前状态 |
| `MODE <name> <brightness>` | `LAMP MODE <name> <brightness> <warmth>` 或 `LAMP ERR` | 切换场景模式；固定亮度模式要求亮度等于其固定值，否则 `LAMP ERR` |
| `SET <brightness> <warmth>` | `LAMP OK`、`LAMP BREATH` 或 `LAMP ERR` | 静态亮度/暖度；若当前为固定亮度场景且 `brightness>0` 返回 `LAMP BREATH`；否则按暖度保持/退出场景后静态混光 |

非法命令或数值越界统一返回 `LAMP ERR`。

## 6. 编译与烧录

依赖：

- Arduino-ESP32 `2.0.12`
- Adafruit NeoPixel `1.12.0`
- 板型 `ESP32C3 Dev Module`，`USB CDC On Boot = Enabled`

Arduino IDE：打开 `LampSerial.ino`，选择上述板型与选项后验证/上传。

Arduino CLI：

```bash
arduino-cli compile --fqbn esp32:esp32:esp32c3:CDCOnBoot=cdc \
  --output-dir out esp32c3/LampSerial
arduino-cli upload -p COM12 --fqbn esp32:esp32:esp32c3:CDCOnBoot=cdc \
  --input-dir out
```

串口调试：115200 打开 USB 串口，发送 `GET`、`SET 30 100`、`MODE ocean 70` 等验证；烧录/调试时避免同时接外部 5V。

## 7. 当前限制

- UART 只接收控制帧，不向主控返回执行确认或状态回读。
- 单通道亮度上限 50/255，整灯最亮静态约 0.3A。
- 场景固定亮度模式（breath/rainbow）不能调亮度，只能切模式或关灯。
- USB 协议与 UART 协议共用同一 `LampState`；通过 USB 修改后由下一次 UART 帧覆盖。
