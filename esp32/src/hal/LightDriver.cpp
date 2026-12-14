#include "LightDriver.h"

#include <Arduino.h>
#include <Wire.h>
#include <stdio.h>
#include <string.h>

#include "../BoardConfig.h"

namespace learm {

/* ============================================================
 * 串口调光模块
 *
 * 帧：A5 5A 04 01 BRI CCT SUM
 *     头部 2 字节 + 长度 1 字节（= 命令+数据+校验）+ 命令字 + 亮度 + 色温 + 校验
 * 没有回包：这类模块一般只收不发，所以 present_ 在 begin() 时按"已配置"置位，
 * 真正的通断要靠 light 输出的肉眼观察或万用表。
 * ============================================================ */

namespace {
constexpr uint8_t kLightHeader1 = 0xA5;
constexpr uint8_t kLightHeader2 = 0x5A;
constexpr uint8_t kLightCmdSet = 0x01;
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

bool UartLightDriver::begin() {
    Serial2.begin(LIGHT_UART_BAUD, SERIAL_8N1, PIN_LIGHT_RX, PIN_LIGHT_TX);
    // 模块无回包，无法探测；只要编译时选中了这条驱动就认为"在"
    present_ = true;
    brightness_ = 0;
    color_temp_ = 50;
    encode(0, color_temp_);  // 上电先发一次灭，避免模块保持上次亮度
    return present_;
}

void UartLightDriver::setBrightness(uint8_t percent) {
    brightness_ = percent > 100 ? 100 : percent;
    encode(brightness_, color_temp_);
}

void UartLightDriver::setColorTemp(uint8_t percent) {
    color_temp_ = percent > 100 ? 100 : percent;
    encode(brightness_, color_temp_);
}

bool UartLightDriver::sendRaw(const uint8_t* data, uint8_t len) {
    if (!data || len == 0) return false;
    Serial2.write(data, len);
    return true;
}

bool RingLightDriver::begin() {
    Serial2.begin(115200, SERIAL_8N1, PIN_LIGHT_RX, PIN_LIGHT_TX);
    return true;
}

bool RingLightDriver::present() const {
    return seen_ && millis() - last_ack_ < 2500;
}

uint32_t RingLightDriver::nextId() {
    if (++id_ == 0) ++id_;
    return id_;
}

bool RingLightDriver::send(uint32_t id, const char* mode, uint8_t bri, uint8_t cct) {
    char frame[48];
    int len = snprintf(frame, sizeof(frame), "RING %lu %s %u %u\n",
                       (unsigned long)id, mode, (unsigned)bri, (unsigned)(100 - cct));
    return len > 0 && len < (int)sizeof(frame) && Serial2.availableForWrite() >= len
        && Serial2.write((const uint8_t*)frame, len) == (size_t)len;
}

uint32_t RingLightDriver::readAck() {
    while (Serial2.available()) {
        const int ch = Serial2.read();
        if (ch == '\n') {
            reply_[used_] = '\0';
            used_ = 0;
            const bool valid = !overflow_;
            overflow_ = false;
            unsigned long id;
            char extra;
            if (valid && sscanf(reply_, "ACK %lu %c", &id, &extra) == 1 && id != 0) return id;
        } else if (ch != '\r') {
            if (used_ < sizeof(reply_) - 1) reply_[used_++] = (char)ch;
            else overflow_ = true;
        }
    }
    return 0;
}

void RingLightDriver::poll(uint32_t now) {
    for (uint32_t ack; (ack = readAck()) != 0;) {
        if (ack == probe_) {
            seen_ = true;
            last_ack_ = now;
        }
    }
    if (now - last_probe_ >= 1000) {
        last_probe_ = now;
        probe_ = nextId();
        // 发送当前状态可在灯板复位或线缆恢复后重新同步。
        send(probe_, mode_, brightness_, color_temp_);
    }
}

void RingLightDriver::apply(uint8_t bri, uint8_t cct) {
    brightness_ = bri;
    color_temp_ = cct;
    send(0, mode_, bri, cct);
}

bool RingLightDriver::confirm(const char* mode, uint8_t bri, uint8_t cct) {
    if (strlen(mode) >= sizeof(mode_)) return false;
    const uint32_t id = nextId();
    if (!send(id, mode, bri, cct)) return false;
    const uint32_t start = millis();
    do {
        if (readAck() == id) {
            strcpy(mode_, mode);
            brightness_ = bri;
            color_temp_ = cct;
            seen_ = true;
            last_ack_ = millis();
            return true;
        }
        delay(1);
    } while (millis() - start < 45);
    return false;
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
