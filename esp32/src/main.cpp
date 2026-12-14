/**
 * @file main.cpp
 * @brief 机械臂台灯 主控固件入口（ESP32 / Arduino 框架）
 *
 * 这里只做四件事：初始化外设、装配对象、把两个通道的字节喂进同一个解析器、
 * 按 5ms 节拍推进 LampApp。业务逻辑一行都不在这个文件里。
 *
 * 两条上位机通道共用同一套协议（0x55 帧 + 文本行）：
 *   - USB 串口（UART0，115200）：永远可用，现场调试的最后一道保险
 *   - WiFi TCP（8266 端口）：视觉/语音/大模型所在 PC 的主通道
 *
 * 视觉识别不在这块板上跑：相机是独立 IPC，PC 取流、推理，再把"看到什么"
 * 用 0x34 事件帧发过来。ESP32 只负责"动"和"亮"。
 */
#include <Arduino.h>

#include "BoardConfig.h"
#include "app/LampApp.h"
#include "comm/CommandService.h"
#include "comm/HostLink.h"
#include "hal/BusServo.h"
#include "hal/LightDriver.h"

using namespace learm;

namespace {

BusServo g_bus;

#if LIGHT_DRIVER == LIGHT_DRIVER_I2C
I2cLightDriver g_light_driver;
#elif LIGHT_DRIVER == LIGHT_DRIVER_UART
UartLightDriver g_light_driver;
#elif LIGHT_DRIVER == LIGHT_DRIVER_RING
RingLightDriver g_light_driver;
#else
NullLightDriver g_light_driver;
#endif

LampApp g_app(&g_bus, &g_light_driver);

// 应答同时写串口和所有 TCP 客户端：盯着串口的人和盯着上位机的人看到的必须一样
NetPrint g_net_print(&g_app.net());
TeePrint g_out(&Serial, &g_net_print);

CommandService g_service(&g_app, &g_out);
HostInput g_input;

uint32_t g_last_tick = 0;
constexpr uint16_t kLoopTickMs = 5;

void dispatch(const HostEvent& ev) {
    if (ev.kind == HostEventKind::Frame) {
        g_service.handle(ev.frame);
    } else if (ev.kind == HostEventKind::Line) {
        // handleText 会就地改写缓冲，这里复制一份，避免动到事件结构
        char line[sizeof(ev.line)];
        strncpy(line, ev.line, sizeof(line) - 1);
        line[sizeof(line) - 1] = '\0';
        g_service.handleText(line);
    }
}

void printBanner() {
    Serial.println();
    Serial.println("=== LampArm Controller ===");
    Serial.printf("firmware : %d.%d.%d\n", FW_VERSION_MAJOR, FW_VERSION_MINOR, FW_VERSION_PATCH);
    Serial.printf("protocol : 0x55 0x55 LEN CMD PAYLOAD  (LEN = payload+2)\n");
    Serial.printf("           text line + OK/ERR 哨兵 + EVT 主动上报\n");
    Serial.printf("servo    : bus, id 2..6 (claw removed)  L4=%.2fcm\n", link4());
    Serial.printf("light    : %s\n", g_light_driver.present() ? "module on UART2" : "not connected");
    Serial.printf("net      : tcp %u  mdns lamp.local\n", NET_TCP_PORT);
    Serial.println("--------------------------");
}

}  // namespace

void setup() {
    Serial.begin(HOST_SERIAL_BAUD);
    delay(200);

    // 总线舵机
    Serial1.begin(BUS_SERIAL_BAUD, SERIAL_8N1, PIN_BUS_RX, PIN_BUS_TX);
    g_bus.begin(&Serial1, PIN_BUS_EN);

    pinMode(PIN_IO_BUZZER, OUTPUT);
    pinMode(PIN_IO_LED, OUTPUT);

    // 参数 → 硬件 → 位姿对齐 → 网络，顺序都在 LampApp 里
    g_app.setLog(&g_out);
    g_app.begin();
#if LIGHT_DRIVER == LIGHT_DRIVER_RING
    g_app.setMode(Mode::Manual);
#endif

    printBanner();
    g_service.printHelp();

#if AUTO_HOME_ON_BOOT
    g_app.arm().home();
#endif
}

void loop() {
    const uint32_t now = millis();

    /* 1) USB 串口 */
    while (Serial.available() > 0) {
        HostEvent ev;
        if (g_input.feed((uint8_t)Serial.read(), now, &ev)) dispatch(ev);
    }

    /* 2) WiFi TCP：可能同时有视觉和语音两个客户端 */
    int c;
    while ((c = g_app.net().read()) >= 0) {
        HostEvent ev;
        if (g_input.feed((uint8_t)c, now, &ev)) dispatch(ev);
    }

    /* 3) 半截帧超时 / 无换行的文本命令自动提交 */
    {
        HostEvent ev;
        if (g_input.poll(now, &ev)) dispatch(ev);
    }

    /* 4) 5ms 节拍：运动结算、动作队列、灯光渐变、规则状态机 */
    if (now - g_last_tick >= kLoopTickMs) {
        g_last_tick = now;
        g_app.update(now);
    }

    /* 5) 状态灯：运动中闪烁，空闲常亮 */
    digitalWrite(PIN_IO_LED, g_app.arm().busy() ? ((now / 200) & 1) : HIGH);
}
