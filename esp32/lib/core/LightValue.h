#pragma once

#include <stdint.h>

namespace learm {

constexpr uint8_t kLampBrightnessMax = 200;

// 仅用于恢复或保存旧固件的配置。用户下发越界时直接拒绝。
inline uint8_t storedBrightness(uint8_t value) {
    return value > kLampBrightnessMax ? kLampBrightnessMax : value;
}

// 灯光命令只接受十进制整数。在窄化为字节前拒绝越界、尾随字符及空参数。
inline bool parseLightValue(const char* text, uint8_t limit, uint8_t& value) {
    if (!text || !*text) return false;
    unsigned n = 0;
    for (; *text; ++text) {
        if (*text < '0' || *text > '9') return false;
        n = n * 10 + (*text - '0');
        if (n > limit) return false;
    }
    value = static_cast<uint8_t>(n);
    return true;
}

}  // namespace learm
