/**
 * @file BoardConfig.h
 * @brief 板级配置：引脚、串口、编译期开关
 *
 * 引脚沿用幻尔 LeArm ESP32 出厂板（主控 ESP32-WROOM，Arduino 框架）。
 * 总线舵机走 Serial1（RX=35/TX=12），由 BUS_EN 控制半双工方向。
 */
#pragma once

#include <stdint.h>

/* ===================== 通信串口 ===================== */

/** 上位机调试/控制串口（USB，UART0） */
#define HOST_SERIAL_BAUD 115200
/** 是否兼容厂家默认的 9600（厂家的 Wonderbot 上位机会用这个波特率） */
#define HOST_SERIAL_BAUD_COMPAT 9600

/** 总线舵机串口（UART1） */
#define BUS_SERIAL_BAUD 115200

/* ===================== 引脚 ===================== */

#define PIN_BUS_TX 12
#define PIN_BUS_RX 35
#define PIN_BUS_EN 14

#define PIN_IO_LED 26
#define PIN_IO_BUZZER 27
#define PIN_IO_BUTTON 36

/* I2C（若补光灯调光模块走 I2C，用这一组） */
#define PIN_IIC_SDA 17
#define PIN_IIC_SCL 16

/* 预留空闲 IO */
#define PIN_SPARE_13 13

/* 补光灯调光模块串口（UART2）。默认挂在 32/33，接线换了只改这两行 */
#define PIN_LIGHT_TX 32
#define PIN_LIGHT_RX 33
#define LIGHT_UART_BAUD 9600

/* ===================== 补光灯驱动选择 ===================== */

#define LIGHT_DRIVER_NONE 0
#define LIGHT_DRIVER_I2C 1
#define LIGHT_DRIVER_UART 2
#define LIGHT_DRIVER_RING 3

/** 当前选用的驱动：外购串口调光模块。模块未接也不影响其它功能。 */
#ifndef LIGHT_DRIVER
#define LIGHT_DRIVER LIGHT_DRIVER_UART
#endif

/* ===================== 网络 ===================== */

/**
 * TCP 服务端口。上位机（视觉/语音）按这个端口连 ESP32。
 * WiFi 账号不写死在这里——存在 NVS 里，首次用串口 `wifi SSID PASS` 配置。
 */
#define NET_TCP_PORT 8266

/** 热点兜底时 WPA2 密码（至少 8 位）。SSID 自动加 MAC 后缀。 */
#define NET_AP_PASSWORD "lamp12345"

/* ===================== 行为开关 ===================== */

/** 上电是否自动回零（灯装好后建议设为 0，避免突然摆臂） */
#define AUTO_HOME_ON_BOOT 0

/** 串口无指令超时后是否自动进入缓停（ms，0 表示关闭） */
#define IDLE_TIMEOUT_MS 0

/* ===================== 版本 ===================== */

#define FW_VERSION_MAJOR 0
#define FW_VERSION_MINOR 4
#define FW_VERSION_PATCH 0

/** 与厂家协议 APP_VERSION_QUERY 的返回字段对齐：0=PWM 舵机 1=总线舵机 */
#define SERVO_TYPE_BUS 1
