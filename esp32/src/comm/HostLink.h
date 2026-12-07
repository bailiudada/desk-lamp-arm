/**
 * @file HostLink.h
 * @brief 上位机通道适配：字节流分流 + 应答广播
 *
 * 串口和 TCP 收进来的是同一种字节流（0x55 帧 + 文本行，可混用），所以解析只写一份：
 *
 *   Serial bytes ─┐
 *                 ├─> HostInput.feed() ─> Frame / Line ─> CommandService
 *   TCP bytes ────┘
 *
 * 应答则反过来：一条指令不管从哪个通道进来，两个通道都要能看到结果
 * ——调试时盯着串口、上位机盯着 TCP，谁也不该漏掉。
 *
 * HostInput 用"返回事件"而不是回调，是为了不让解析层反过来依赖业务层。
 */
#pragma once

#include <Arduino.h>

#include "FrameCodec.h"
#include "NetLink.h"

namespace learm {

enum class HostEventKind : uint8_t {
    None = 0,
    Frame,
    Line,
};

struct HostEvent {
    HostEventKind kind = HostEventKind::None;
    Frame frame;
    char line[80] = {0};
};

class HostInput {
   public:
    /** 塞一个字节；产生完整事件时返回 true */
    bool feed(uint8_t b, uint32_t now, HostEvent* out);

    /** 处理超时：帧解析卡住要放弃，文本命令无换行要自动提交 */
    bool poll(uint32_t now, HostEvent* out);

    void reset();

    /** 最近一次收到字节的时刻（用于判断总线空闲） */
    uint32_t lastRxMs() const { return rx_ms_; }

   private:
    static constexpr uint8_t kTextMax = 80;
    static constexpr uint32_t kFrameTimeoutMs = 500;    // 帧发一半就断了
    static constexpr uint32_t kTextIdleCommitMs = 200;  // 串口助手常不发 \n

    FrameDecoder decoder_;
    char text_[kTextMax] = {0};
    uint8_t text_len_ = 0;
    uint32_t rx_ms_ = 0;

    bool commitText(uint32_t now, HostEvent* out);
};

/**
 * @brief 把 NetLink 包成 Print，供 TeePrint 复用
 *
 * 没有客户端时 write 返回 0，Print 层不会因此报错，正好符合"没人听就不发"。
 */
class NetPrint : public Print {
   public:
    explicit NetPrint(NetLink* net) : net_(net) {}
    size_t write(uint8_t c) override { return net_ ? net_->write(&c, 1) : 0; }
    size_t write(const uint8_t* buffer, size_t size) override {
        return net_ ? net_->write(buffer, size) : 0;
    }

   private:
    NetLink* net_ = nullptr;
};

/**
 * @brief 双通道输出：同时写主通道（串口）和网络
 *
 * 顺序上先写串口：即使 TCP 拥塞导致慢，本地调试也不该被拖住。
 */
class TeePrint : public Print {
   public:
    TeePrint(Print* primary, Print* secondary) : primary_(primary), secondary_(secondary) {}

    size_t write(uint8_t c) override;
    size_t write(const uint8_t* buffer, size_t size) override;

    void setSecondary(Print* p) { secondary_ = p; }

   private:
    Print* primary_ = nullptr;
    Print* secondary_ = nullptr;
};

}  // namespace learm
