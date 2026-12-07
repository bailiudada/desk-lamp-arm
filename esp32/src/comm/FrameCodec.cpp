#include "FrameCodec.h"

namespace learm {

bool FrameDecoder::push(uint8_t byte, Frame& out) {
    switch (state_) {
        case State::Header1:
            if (byte == kHeader) state_ = State::Header2;
            return false;

        case State::Header2:
            if (byte == kHeader) {
                state_ = State::Len;
            } else if (byte != kHeader) {
                state_ = State::Header1;
            }
            return false;

        case State::Len:
            if (byte < 2) {  // 非法长度，重新找帧头
                state_ = State::Header1;
                return false;
            }
            if (byte - 2 > kMaxPayload) {
                state_ = State::Header1;
                return false;
            }
            buffer_.len = byte;
            state_ = State::Cmd;
            return false;

        case State::Cmd:
            buffer_.cmd = byte;
            index_ = 0;
            if (buffer_.payloadLen() == 0) {
                out = buffer_;
                state_ = State::Header1;
                return true;
            }
            state_ = State::Data;
            return false;

        case State::Data:
            buffer_.payload[index_++] = byte;
            if (index_ >= buffer_.payloadLen()) {
                out = buffer_;
                state_ = State::Header1;
                return true;
            }
            return false;
    }
    return false;
}

uint8_t encodeFrame(uint8_t cmd, const uint8_t* payload, uint8_t payload_len, uint8_t* out,
                    uint8_t out_capacity) {
    const uint8_t total = (uint8_t)(payload_len + 4);
    if (out_capacity < total) return 0;

    out[0] = kHeader;
    out[1] = kHeader;
    out[2] = (uint8_t)(payload_len + 2);
    out[3] = cmd;
    for (uint8_t i = 0; i < payload_len; ++i) out[4 + i] = payload[i];
    return total;
}

}  // namespace learm
