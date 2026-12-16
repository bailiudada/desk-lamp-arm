# ESP32-C3 圆环灯板固件

[`LampSerial/LampSerial.ino`](LampSerial/LampSerial.ino) 是 S03 联调使用的 Arduino 源码。它控制 GPIO3 上的 24 颗 NeoPixel 灯珠，支持白光、暖光、夜光、呼吸、彩色呼吸、海洋、红色警示和紫色入睡八种灯效。

## 两种控制入口

1. **机械臂主控 UART 控灯（正式用法）**
   - 机械臂主控（`esp32/`）的 UART2 TX=GPIO32 接灯板 GPIO6（UART1 RX），9600 8N1。
   - 主控 `light BRI CCT` 会下发帧 `A5 5A 04 01 BRI CCT SUM`，`SUM = (0x01 + BRI + CCT) & 0xFF`；
     灯板按 `warmth = 100 - CCT` 转成亮度/暖度直接显示（静态白光↔暖光），不需要 USB。
   - 主控 `lightmode MODE BRI` 会下发帧 `A5 5A 04 02 MODE BRI SUM`，`SUM = (0x02 + MODE + BRI) & 0xFF`；
     MODE 0–7 依次为 `white/warm/night/breath/rainbow/ocean/warning/sleep`，灯板自己播放动态灯效。
   - 机械臂主控 UART2 RX=GPIO33 可接灯板 GPIO7（UART1 TX）备用，当前单向控制不用接。
   - **供电**：正常运行时灯板 5V/GND 从机械臂侧 5V/GND 引，共地；USB 只在首次烧录/调试时插。
     注意不要同时从 USB 和机械臂侧给 5V 引脚供电（烧录时先断开机械臂侧 5V，避免两路电源倒灌）。
2. **USB 串口控灯（调试/联调用）**
   - 115200 波特率的 USB 串口，口令见 [S03 演示说明](../host/README.md#s03-本轮演示)；
     保留用于开发调试和烧录，正式产品不插 USB。

## 编译

使用 Arduino-ESP32 `2.0.12` 和 Adafruit NeoPixel `1.12.0`。在 Arduino IDE 中打开 `LampSerial.ino`，选择 `ESP32C3 Dev Module`，把 `USB CDC On Boot` 设为 `Enabled`，然后点「验证」。也可以在仓库根目录用已装好上述依赖的 Arduino CLI 编译：

```bash
arduino-cli compile --fqbn esp32:esp32:esp32c3:CDCOnBoot=cdc esp32c3/LampSerial
```

机械臂使用另一块 ESP32 主控，源码与构建入口见 [机械臂主控工程](../esp32/README.md)。
UART 接线与现场步骤见 [硬件与接线](../docs/硬件与接线.md)。
