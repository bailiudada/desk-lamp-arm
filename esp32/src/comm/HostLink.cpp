#include "HostLink.h"

#include <string.h>

namespace learm {

bool HostInput::commitText(uint32_t now, HostEvent* out) {
    (void)now;
    if (text_len_ == 0) return false;
    text_[text_len_] = '\0';
    out->kind = HostEventKind::Line;
    strncpy(out->line, text_, sizeof(out->line) - 1);
    out->line[sizeof(out->line) - 1] = '\0';
    text_len_ = 0;
    return true;
}

bool HostInput::feed(uint8_t b, uint32_t now, HostEvent* out) {
    out->kind = HostEventKind::None;
    rx_ms_ = now;

    // 帧头优先：0x55 只有在解析器空闲时才当帧起点
    if (decoder_.idle() && b != kHeader) {
        if (b == '\n' || b == '\r') {
            return commitText(now, out);
        }
        // 可打印 ASCII 与 UTF-8 多字节字符（如中文 SSID）都算文本；首字节 0x55 已在上面让给二进制帧
        if (b >= 0x20 && b != 0x7F) {
            if (text_len_ < kTextMax - 1) {
                text_[text_len_++] = (char)b;
            }
            return false;
        }
        // 其余控制字节：丢弃未完成的文本，避免脏字符混进命令
        text_len_ = 0;
        return false;
    }

    // 进帧就说明这行文本不完整，直接丢弃
    text_len_ = 0;

    Frame frame;
    if (decoder_.push(b, frame)) {
        out->kind = HostEventKind::Frame;
        out->frame = frame;
        return true;
    }
    return false;
}

bool HostInput::poll(uint32_t now, HostEvent* out) {
    out->kind = HostEventKind::None;

    if (!decoder_.idle() && now - rx_ms_ > kFrameTimeoutMs) {
        decoder_.reset();
        return false;
    }

    // 文本命令不强制行尾：很多串口助手默认不发 \n，只认换行会让人以为固件死了
    if (text_len_ > 0 && decoder_.idle() && now - rx_ms_ > kTextIdleCommitMs) {
        return commitText(now, out);
    }
    return false;
}

void HostInput::reset() {
    decoder_.reset();
    text_len_ = 0;
}

size_t TeePrint::write(uint8_t c) {
    const size_t n = primary_ ? primary_->write(c) : 0;
    if (secondary_) secondary_->write(c);
    return n;
}

size_t TeePrint::write(const uint8_t* buffer, size_t size) {
    const size_t n = primary_ ? primary_->write(buffer, size) : 0;
    if (secondary_) secondary_->write(buffer, size);
    return n;
}

}  // namespace learm
