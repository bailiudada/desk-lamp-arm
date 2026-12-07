/**
 * @file BusServo.h
 * @brief 总线舵机驱动（Lobot / LX-16A 协议，半双工单总线）
 *
 * 帧格式：0x55 0x55 ID LEN CMD P1 P2 ... CHECKSUM
 *   LEN    = 指令+参数+校验的字节数（不含帧头和自身）
 *   CHECKSUM = ~(ID + LEN + CMD + 参数) 取低 8 位
 *
 * 位置量程 0..1000，中位 500。台灯实际只用 125..875。
 */
#pragma once

#include <Arduino.h>

#include "JointMap.h"

namespace learm {

class BusServo {
   public:
    void begin(HardwareSerial* serial, int en_pin);
    bool ready() const { return serial_ != nullptr; }

    /** 单舵机：目标位置 + 运行时长（ms，舵机内部线性插值） */
    void setPosition(uint8_t id, uint16_t position, uint16_t time_ms);

    /** 批量下发，同一时长保证协调运动 */
    void setPositions(const ServoCommand* cmds, uint8_t count, uint16_t time_ms);

    /** 读当前位置，失败返回 -1 */
    int readPosition(uint8_t id);

    /**
     * @brief 诊断用：向指定 ID 发位置读取请求，把窗口期内收到的原始字节抄出来
     * @param out 输出缓冲，收到的字节原样写入
     * @param cap 缓冲容量
     * @param window_ms 采集窗口
     * @param switch_dir true=读时把 EN 拉低（厂家做法），false=保持发送电平
     * @return 实际收到的字节数
     */
    uint8_t probe(uint8_t id, uint8_t* out, uint8_t cap, uint16_t window_ms = 40,
                  bool switch_dir = true);

    /** 掉电/松力（部分型号支持），失败忽略 */
    void setTorque(uint8_t id, bool enable);

   private:
    HardwareSerial* serial_ = nullptr;
    int en_pin_ = -1;

    void sendFrame(uint8_t* buf, uint8_t len);
    static uint8_t checksum(const uint8_t* buf, uint8_t len_without_sum);
};

}  // namespace learm
