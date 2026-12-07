#include "BusServo.h"

namespace learm {
namespace {
constexpr uint8_t kFrameHeader = 0x55;
constexpr uint8_t kCmdMoveTimeWrite = 1;  // 位置+时间控制
constexpr uint8_t kCmdPosRead = 28;
constexpr uint8_t kCmdLoadUnload = 31;

constexpr uint8_t kDirTx = HIGH;  // 发送方向（经 485/缓冲器时用）
constexpr uint8_t kDirRx = LOW;
}  // namespace

void BusServo::begin(HardwareSerial* serial, int en_pin) {
    serial_ = serial;
    en_pin_ = en_pin;
    if (en_pin_ >= 0) {
        pinMode(en_pin_, OUTPUT);
        digitalWrite(en_pin_, kDirTx);
    }
}

uint8_t BusServo::checksum(const uint8_t* buf, uint8_t len_without_sum) {
    uint16_t sum = 0;
    for (uint8_t i = 2; i < len_without_sum; ++i) sum += buf[i];
    sum = ~sum;
    return (uint8_t)sum;
}

void BusServo::sendFrame(uint8_t* buf, uint8_t len) {
    if (!serial_) return;
    buf[len - 1] = checksum(buf, len - 1);
    if (en_pin_ >= 0) digitalWrite(en_pin_, kDirTx);
    serial_->write(buf, len);
    serial_->flush();
}

void BusServo::setPosition(uint8_t id, uint16_t position, uint16_t time_ms) {
    if (!serial_) return;
    if (position > 1000) position = 1000;

    uint8_t buf[10];
    buf[0] = kFrameHeader;
    buf[1] = kFrameHeader;
    buf[2] = id;
    buf[3] = 7;
    buf[4] = kCmdMoveTimeWrite;
    buf[5] = (uint8_t)(position & 0xFF);
    buf[6] = (uint8_t)((position >> 8) & 0xFF);
    buf[7] = (uint8_t)(time_ms & 0xFF);
    buf[8] = (uint8_t)((time_ms >> 8) & 0xFF);
    sendFrame(buf, 10);
}

void BusServo::setPositions(const ServoCommand* cmds, uint8_t count, uint16_t time_ms) {
    for (uint8_t i = 0; i < count; ++i) {
        setPosition(cmds[i].id, cmds[i].position, time_ms);
    }
}

int BusServo::readPosition(uint8_t id) {
    // 采集交给 probe（时序只有一处，实测这块板必须发完立刻切接收，
    // 厂家那两段 500us / 5ms 延时会在舵机开口后才切，回包被驱动挡掉）
    uint8_t buf[12];
    const uint8_t n = probe(id, buf, sizeof(buf), 25, true);
    if (n < 8) return -1;

    // 回包前面常带一个 0x00 毛刺，逐偏移扫，取第一个校验通过的帧：
    //   55 55 ID LEN CMD pos_l pos_h SUM     总长 = LEN + 3
    for (uint8_t i = 0; i + 7 < n; ++i) {
        if (buf[i] != kFrameHeader || buf[i + 1] != kFrameHeader) continue;
        if (i + 4 > n) break;
        const uint8_t total = (uint8_t)(buf[i + 3] + 3);
        if (total < 5 || (uint16_t)i + total > n) continue;
        if (buf[i + 4] != kCmdPosRead) continue;
        if (checksum(&buf[i], (uint8_t)(total - 1)) != buf[i + total - 1]) continue;
        return (int16_t)(((uint16_t)buf[i + 6] << 8) | buf[i + 5]);
    }
    return -1;
}

uint8_t BusServo::probe(uint8_t id, uint8_t* out, uint8_t cap, uint16_t window_ms,
                        bool switch_dir) {
    if (!serial_ || !out || cap == 0) return 0;

    while (serial_->available()) serial_->read();

    uint8_t req[6];
    req[0] = kFrameHeader;
    req[1] = kFrameHeader;
    req[2] = id;
    req[3] = 3;
    req[4] = kCmdPosRead;
    sendFrame(req, 6);

    if (en_pin_ >= 0 && switch_dir) digitalWrite(en_pin_, kDirRx);

    uint8_t n = 0;
    const uint32_t deadline = millis() + window_ms;
    while (millis() < deadline) {
        while (serial_->available()) {
            const uint8_t b = (uint8_t)serial_->read();
            if (n < cap) out[n++] = b;
            delayMicroseconds(100);
        }
        delay(1);
    }

    if (en_pin_ >= 0) digitalWrite(en_pin_, kDirTx);
    return n;
}

void BusServo::setTorque(uint8_t id, bool enable) {
    if (!serial_) return;
    uint8_t buf[7];
    buf[0] = kFrameHeader;
    buf[1] = kFrameHeader;
    buf[2] = id;
    buf[3] = 4;
    buf[4] = kCmdLoadUnload;
    buf[5] = enable ? 1 : 0;
    sendFrame(buf, 7);
}

}  // namespace learm
