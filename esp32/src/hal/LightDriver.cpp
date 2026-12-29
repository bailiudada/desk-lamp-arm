#include "LightDriver.h"

#include <Arduino.h>
#include <Wire.h>

#include "../BoardConfig.h"

namespace learm {

/* ============================================================
 * 串口调光模块
 *
 * 帧：A5 5A 04 CMD A B SUM
 *     头部 2 字节 + 长度 1 字节（= 命令+数据+校验）+ 命令字 + 两个数据字节 + 校验
 *     CMD=0x01：A=亮度（0..200），B=色温（0..100）
 *     CMD=0x02：A=灯效编号 0..7，B=亮度（0..200）
 * 没有回包：这类模块一般只收不发，所以 present_ 在 begin() 时按"已配置"置位，
 * 真正的通断要靠 light 输出的肉眼观察或万用表。
 * ============================================================ */

namespace {
constexpr uint8_t kLightHeader1 = 0xA5;
constexpr uint8_t kLightHeader2 = 0x5A;
constexpr uint8_t kLightCmdSet = 0x01;
constexpr uint8_t kLightCmdMode = 0x02;
constexpr uint8_t kSceneCount = 8;
}  // namespace

void UartLightDriver::encode(uint8_t bri, uint8_t cct) {
    uint8_t frame[7];
    frame[0] = kLightHeader1;
    frame[1] = kLightHeader2;
    frame[2] = 0x04;  // 后续 4 字节：命令 + 亮度 + 色温 + 校验
    frame[3] = kLightCmdSet;
    frame[4] = bri;
    frame[5] = cct;
    frame[6] = (uint8_t)((frame[3] + frame[4] + frame[5]) & 0xFF);
    Serial2.write(frame, sizeof(frame));
}

void UartLightDriver::encodeMode(uint8_t modeId, uint8_t bri) {
    uint8_t frame[7];
    frame[0] = kLightHeader1;
    frame[1] = kLightHeader2;
    frame[2] = 0x04;
    frame[3] = kLightCmdMode;
    frame[4] = modeId;
    frame[5] = bri;
    frame[6] = (uint8_t)((frame[3] + frame[4] + frame[5]) & 0xFF);
    Serial2.write(frame, sizeof(frame));
}

bool UartLightDriver::setMode(uint8_t modeId, uint8_t bri) {
    if (modeId >= kSceneCount || bri > brightnessMax()) return false;
    brightness_ = bri;
    encodeMode(modeId, brightness_);
    return true;
}

bool UartLightDriver::begin() {
    Serial2.begin(LIGHT_UART_BAUD, SERIAL_8N1, PIN_LIGHT_RX, PIN_LIGHT_TX);
    // 模块无回包，无法探测；只要编译时选中了这条驱动就认为"在"
    present_ = true;
    brightness_ = 0;
    color_temp_ = 50;
    encode(0, color_temp_);  // 上电先发一次灭，避免模块保持上次亮度
    return present_;
}

void UartLightDriver::setBrightness(uint8_t value) {
    apply(value, color_temp_);
}

void UartLightDriver::setColorTemp(uint8_t percent) {
    apply(brightness_, percent);
}

void UartLightDriver::apply(uint8_t brightness, uint8_t colorTemp) {
    // 亮度和色温在同一帧下发，避免先用旧色温点亮、再发重复帧。
    if (brightness > brightnessMax() || colorTemp > 100) return;
    brightness_ = brightness;
    color_temp_ = colorTemp;
    encode(brightness_, color_temp_);
}

bool UartLightDriver::sendRaw(const uint8_t* data, uint8_t len) {
    if (!data || len == 0) return false;
    Serial2.write(data, len);
    return true;
}

/* ============================================================
 * I2C 调光模块（备选）
 * ============================================================ */

void I2cLightDriver::writeReg(uint8_t reg, uint8_t value) {
    Wire.beginTransmission(addr_);
    Wire.write(reg);
    Wire.write(value);
    Wire.endTransmission();
}

bool I2cLightDriver::begin() {
    Wire.begin(PIN_IIC_SDA, PIN_IIC_SCL);
    Wire.beginTransmission(addr_);
    present_ = (Wire.endTransmission() == 0);
    return present_;
}

void I2cLightDriver::setBrightness(uint8_t percent) {
    brightness_ = percent > 100 ? 100 : percent;
    if (present_) writeReg(0x00, brightness_);
}

void I2cLightDriver::setColorTemp(uint8_t percent) {
    color_temp_ = percent > 100 ? 100 : percent;
    if (present_) writeReg(0x01, color_temp_);
}

}  // namespace learm
