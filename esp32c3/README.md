# ESP32-C3 圆环灯板固件

[`LampSerial/LampSerial.ino`](LampSerial/LampSerial.ino) 是 ESP32-C3 灯板的 Arduino 固件：驱动 24 颗 NeoPixel 圆环灯珠，提供静态亮度/色温混光与 8 种场景灯效，接收机械臂主控 UART 帧控制，同时保留 USB 串口调试协议。

## 1. 硬件与引脚

| 功能 | 引脚 / 参数 |
|---|---|
| NeoPixel 灯环 | GPIO3，24 颗，GRB + 800kHz，单通道输出上限 200 |
| 外部按键 | GPIO1，低有效，25ms 消抖；按键循环本地预设 |
| BOOT 按键 | GPIO9，低有效；同样循环本地预设 |
| 主控 UART | UART1：RX=GPIO6，TX=GPIO7，**9600 8N1** |
| USB 调试 | USB CDC，`Serial` 115200 |
| 供电 | 建议使用独立的 5 V、至少 2 A 稳压电源，与主控共地。现场灯板 USB 仅用于烧录 |

与机械臂主控接线：

| 机械臂主控 ESP32 | 灯板 ESP32-C3 | 说明 |
|---|---|---|
| `PA4` / GPIO32，UART2 TX | `J4 IO6`，UART1 RX | 主控 → 灯板控制帧 |
| `PA5` / GPIO33，UART2 RX | `J4 IO7`，UART1 TX | 备用，当前固件不发送回执 |
| 不接主控 5V | J4 5V | 接独立稳压电源的 5 V 输出 |
| GND | J4 GND | 必须共地 |

**禁止 USB 和外部 5V 并接。** 烧录灯板前先断开接入灯板的 5V，烧录完成后先拔掉灯板 USB，再恢复外部供电。

按每颗灯珠满白 60 mA 估算，`white` 场景亮度 200 时，仅灯珠约需 `24 × 60 mA × 200 / 255 ≈ 1.13 A`。实际电流取决于灯珠型号、颜色和供电条件。还需为灯板控制器及其他共用电源的负载留足余量。

**4Pin 和 1.5 mm 间距只说明针数与间距。** 需按具体连接器、端子及线材规格核对 5V 与 GND 各自的持续载流能力。亮度上限无法代替过流保护。先从低亮度开始，逐步加亮并检查压降、接头和灯板温升。

亮度按 0–200 原始整数逐格调整，共 201 档。上电默认熄灭。旧预设在范围内按原值执行，超过 200 的亮度指令会被拒绝。色温和暖度仍为 0–100。

## 2. 软件结构

`LampSerial.ino` 由以下部分组成：

### 2.1 灯效定义

- `Rgb`：各颜色通道的相对强度，范围 0～100。
- `LampMode`：模式名、`warmth`（0 白光 ~ 100 暖光）、`fixedBrightness`（非 0 表示固定亮度）、调色板、颜色数、周期 `cycleMs`（0 为静态色）、`spreadAroundRing`（是否按灯环相位铺开）。
- `kModes[]`：8 种模式的参数表（见第 4 节）。
- `LampState`：当前亮度、暖度、模式指针（`nullptr` 表示静态混光）。
- `kPresets[]` 保留原来的四档按键循环，依次为关灯、冷白 38、冷白 100、暖光 20。

### 2.2 混光与渲染

- `staticChannel(white, warm)` 按暖度混合冷白 `(100,100,94)` 和暖光 `(100,44,12)` 的配色百分比，再乘以原始亮度并四舍五入。亮度 200 时，冷白为 `(200,200,188)`，暖光为 `(200,88,24)`。
- `sceneColor(elapsed)` 按 `cycleMs` 对调色板做余弦缓动插值。可调场景在非零亮度下保留最小可见色。
- `scaleChannel(percent)` 将灯效配色换算为 `round(percent × brightness / 100)`。例如 `white` 场景的 100 档输出 `(100,100,100)`，200 档输出 `(200,200,200)`。
- `showLamp(now)`：静态模式整环 `fill` 混光色；场景模式按 `spreadAroundRing` 决定整环同色或沿灯环相位偏移逐像素渲染；记录 `sceneFrameAt`。
- 主循环每 25ms（`kSceneFrameMs`）刷新动态场景；静态模式不重刷。

### 2.3 输入解析

- **UART 控制帧**（`pollArmLight`）从字节流中解析 7 字节帧 `A5 5A 04 CMD A1 A2 SUM`，校验通过后调用 `applyArmLight` 或 `applyArmMode`。
- **USB 文本命令**（`handleLine`）按行解析 `GET`、`LIMITS`、`MODE` 和 `SET`，见第 5 节。
- **本地按键**：`ActiveLowInput` 25ms 消抖，按下一次切换下一档 `kPresets`。

### 2.4 初始化

`setup()`：初始化按键、NeoPixel、`showLamp()`、USB `Serial.begin(115200)`、`armSerial.begin(9600, SERIAL_8N1, 6, 7)`。`loop()`：处理按键、动态场景刷新、UART 帧解析、USB 行解析，末尾 `delay(1)`。

## 3. UART 控制帧（主控 → 灯板）

帧格式为 `A5 5A 04 CMD A1 A2 SUM`，`SUM = (CMD + A1 + A2) & 0xFF`。亮度可以是 `0xA5` 或 `0x5A`，但不得高于 `0xC8`（200）。校验值仍可为 `0xFF`。解析器检查完整的 7 字节，失败时前进一个字节重新查找帧头。越界帧即使校验和正确也会被拒绝，保持原灯光状态。

| 命令 | CMD | A1 | A2 | 行为 |
|---|---|---|---|---|
| 静态亮度/色温 | `0x01` | `BRI` 0..200 | `CCT` 0..100 | 按 `warmth = 100 - CCT` 启用静态混光 |
| 场景灯效 | `0x02` | `MODE` 0..7 | `BRI` 0..200 | 亮度 0 关灯并退出场景，正值时启用对应灯效 |

说明：

- 静态命令重复相同亮度/暖度时不重绘。
- 场景命令在相同模式和亮度下不重绘。正亮度下，`breath` 和 `rainbow` 分别固定为 35、60 档。
- 场景动画由灯板本地计时刷新，主控场景期间不再发送亮度帧。
- 当前 UART 为单向控制，灯板不回 ACK。

## 4. 场景灯效表

| MODE | 名称 | warmth | 固定档位（0 表示可调） | 调色板百分比/周期 | 说明 |
|---:|---|---:|---:|---|---|
| 0 | `white` | 0 | 0 | 单色 (100,100,100) | 冷白/白光 |
| 1 | `warm` | 100 | 0 | 单色 (100,44,12) | 暖光 |
| 2 | `night` | 100 | 0 | 单色 (52,14,0) | 低亮度夜灯 |
| 3 | `breath` | 100 | 35 | 2 色，3600ms | 暖光呼吸渐亮渐暗 |
| 4 | `rainbow` | 0 | 60 | 12 色，21600ms | 多色呼吸轮换 |
| 5 | `ocean` | 0 | 0 | 3 色，9000ms，沿灯环铺开 | 蓝青渐变流动 |
| 6 | `warning` | 0 | 0 | 2 色，2600ms | 红色警示脉动 |
| 7 | `sleep` | 0 | 0 | 3 色，18000ms | 蓝紫/暖紫渐变 |

## 5. USB 调试文本协议（115200，行尾 `\n`）

`brightness` 为 0–200 整数，`warmth` 为 0–100 整数。任意有效模式下，`SET 0 0` 都能关灯。

| 命令 | 响应 | 行为 |
|---|---|---|
| `GET` | `LAMP STATE <brightness> <warmth>` | 返回当前状态 |
| `LIMITS` | `LAMP LIMITS 200 100` | 只读，依次返回亮度上限 200 和暖度上限 100，不改变灯光状态 |
| `MODE <name> <brightness>` | `LAMP MODE <name> <brightness> <warmth>` 或 `LAMP ERR` | 0 关灯并退出场景。正值时呼吸和彩虹仅接受各自的固定档位，其他模式可调 |
| `SET <brightness> <warmth>` | `LAMP OK`、`LAMP BREATH` 或 `LAMP ERR` | 静态亮度/暖度；若当前为固定亮度场景且 `brightness>0` 返回 `LAMP BREATH`；否则按暖度保持/退出场景后静态混光 |

非法命令或数值越界统一返回 `LAMP ERR`。例如 `SET 201 0` 和 `MODE white 201` 均被拒绝，灯光状态保持不变。

## 6. 编译与烧录

依赖：

- Arduino-ESP32 原项目使用 `2.0.12`，本版已用 `3.3.7-cn` 编译通过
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

请把示例中的 `COM12` 替换为灯板实际串口。先更新 **ESP32-C3 灯板固件**。烧录后保持外部 5V 断开，可用 115200 串口发送只读命令 `LIMITS`，确认返回 `LAMP LIMITS 200 100`。关闭串口，拔掉灯板 USB 后再更新 ESP32 主控并重启上位机。主控 `status` 返回 `bri_max=200` 时，网页可调至 200。旧主控保留 0–100。主控收不到灯板版本回执，需分别核对两块板。

### Windows 本机已有编译产物时

先断开接入灯板的外部 5V，再把 **C3 灯板** 接入 USB。在项目根目录的 PowerShell 中列出串口，确认新出现的灯板端口。仅使用本版上限为 200 的编译产物。

```powershell
$cli = 'D:\Arduino CLI\arduino-cli.exe'
& $cli board list
```

核对端口后再执行上传，不能选择机械臂主控的端口。

```powershell
$port = Read-Host '请输入 ESP32-C3 灯板串口，如 COM12'
$out = Read-Host '请输入本版固件的 out 目录完整路径'
& $cli upload --port $port --fqbn esp32:esp32:esp32c3:CDCOnBoot=cdc --input-dir $out '.\esp32c3\LampSerial'
```

上传成功后拔掉灯板 USB，按[快速上手](../快速上手.md)第 3.1 节更新主控，再恢复供电。先从低亮度开始，确认供电与温升正常后再逐档调亮。

## 7. 离线回归测试

在仓库根目录用 PowerShell 和支持 C++17 的 g++ 运行。测试直接编译 `LampSerial.ino`，仅使用 `tests/` 中的模拟串口、按钮与灯环，无需连接硬件。

```powershell
$testExe = Join-Path $env:TEMP 'test-lamp-c3.exe'
g++ -std=c++17 -Wall -Wextra -O2 -Iesp32c3/tests esp32c3/tests/test_lamp.cpp -o $testExe
if ($LASTEXITCODE -eq 0) { & $testExe }
```

覆盖上电与本地预设、`LIMITS` 只读查询、201 × 101 组静态亮度和色温、8 × 201 组场景和亮度、坏帧恢复、UART 和 USB 的越界拒绝，以及异常状态下的输出上限。模拟测试无法验证供电、发热或实际灯珠输出。

## 8. 当前限制

- UART 只接收控制帧，不向主控返回执行确认或状态回读。
- 全白满档时要确认供电与散热，见第 1 节。
- 场景固定亮度模式（breath/rainbow）不能调亮度，只能切模式或关灯。
- USB 协议与 UART 协议共用同一 `LampState`；通过 USB 修改后由下一次 UART 帧覆盖。
