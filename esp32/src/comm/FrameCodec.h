/**
 * @file FrameCodec.h
 * @brief 串口帧编解码（沿用幻尔 0x55 0x55 协议，扩展自定义命令）
 *
 * 帧结构：
 *   0x55 0x55 LEN CMD PAYLOAD[LEN-2] CHECKSUM?  —— 本协议不校验和
 *
 *   LEN = 载荷长度 + 2，即载荷长度 = LEN - 2。
 *   LEN=2 表示只有命令字、无载荷，整帧 4 字节。
 *   整帧长度 = LEN + 2。
 *
 * 与厂家固件的解析逻辑完全一致（见 PC_BLE_CTL::unpack），
 * 因此厂家的 Wonderbot 上位机仍然可以正常识别与查询。
 */
#pragma once

#include <stdint.h>

namespace learm {

constexpr uint8_t kHeader = 0x55;
constexpr uint8_t kMaxPayload = 32;

struct Frame {
    uint8_t cmd = 0;
    uint8_t len = 2;  // 载荷长度 + 2
    uint8_t payload[kMaxPayload] = {0};

    uint8_t payloadLen() const { return len >= 2 ? (uint8_t)(len - 2) : 0; }
};

/** 逐字节喂入，凑满一帧返回 true */
class FrameDecoder {
   public:
    bool push(uint8_t byte, Frame& out);
    void reset() { state_ = State::Header1; }

    /** 当前不在帧中间（用于区分文本命令行与二进制帧） */
    bool idle() const { return state_ == State::Header1; }

   private:
    enum class State : uint8_t { Header1, Header2, Len, Cmd, Data };
    State state_ = State::Header1;
    Frame buffer_;
    uint8_t index_ = 0;
};

/**
 * @brief 组帧
 * @param out 输出缓冲，容量需 >= payload_len + 4
 * @return 实际写入长度，容量不足返回 0
 */
uint8_t encodeFrame(uint8_t cmd, const uint8_t* payload, uint8_t payload_len, uint8_t* out,
                    uint8_t out_capacity);

/** 小端读写工具，避免上位机/下位机字节序踩坑 */
inline void writeU16(uint8_t* p, uint16_t v) {
    p[0] = (uint8_t)(v & 0xFF);
    p[1] = (uint8_t)((v >> 8) & 0xFF);
}
inline uint16_t readU16(const uint8_t* p) { return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8)); }
inline int16_t readI16(const uint8_t* p) { return (int16_t)readU16(p); }

}  // namespace learm
