# ESP32-C3 圆环灯板固件

[`LampSerial/LampSerial.ino`](LampSerial/LampSerial.ino) 是 S03 联调使用的 Arduino 源码。它控制 GPIO3 上的 24 颗 NeoPixel 灯珠，支持白光、暖光、夜光、呼吸、彩色呼吸、海洋、红色警示和紫色入睡八种灯效。上位机通过 115200 波特率的 USB 串口控制灯板，口令见 [S03 演示说明](../host/README.md#s03-本轮演示)。

## 编译

使用 Arduino-ESP32 `2.0.12` 和 Adafruit NeoPixel `1.12.0`。在 Arduino IDE 中打开 `LampSerial.ino`，选择 `ESP32C3 Dev Module`，把 `USB CDC On Boot` 设为 `Enabled`，然后点「验证」。也可以在仓库根目录用已装好上述依赖的 Arduino CLI 编译：

```bash
arduino-cli compile --fqbn esp32:esp32:esp32c3:CDCOnBoot=cdc esp32c3/LampSerial
```

机械臂使用另一块 ESP32 主控，源码与构建入口见 [机械臂主控工程](../esp32/README.md)。
第三周由机械臂 UART2 控灯，接线和验收见 [第三周现场联调](../docs/第三周现场联调.md)。
