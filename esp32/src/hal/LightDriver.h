/**
 * @file LightDriver.h
 * @brief 补光灯驱动抽象（外购调光模块，接口协议待现场确认）
 *
 * 约定：
 *   brightness 0..100  （百分比，0 = 灭）
 *   colorTemp  0..100  （0 = 最暖，100 = 最冷）
 *
 * 台灯的"平滑/呼吸/闪烁"不在这里做——那是 LightController 的事。这一层只负责
 * "把一个亮度色温值变成模块能懂的一帧数据"，所以它必须足够薄，换模块只改这一层。
 *
 * 外购模块的协议往往只有一页纸，甚至没有。因此额外提供 sendRaw()：
 * 拿到模块先用串口助手/`lraw` 命令试出真实帧格式，再回来改 encode() 一处即可。
 */
#pragma once

#include <stdint.h>

namespace learm {

class LightDriver {
   public:
    virtual ~LightDriver() {}

    virtual bool begin() = 0;

    /** 该驱动是否真的连上了硬件 */
    virtual bool present() const = 0;
    virtual void poll(uint32_t now) { (void)now; }
    virtual bool hasRing() const { return false; }
    virtual bool confirm(const char*, uint8_t, uint8_t) { return false; }

    virtual void setBrightness(uint8_t percent) = 0;
    virtual void setColorTemp(uint8_t percent) = 0;

    /** 一次设定，减少总线往返 */
    virtual void apply(uint8_t brightness, uint8_t colorTemp) {
        setBrightness(brightness);
        setColorTemp(colorTemp);
    }

    /** 裸字节透传，仅用于现场摸协议；默认不支持 */
    virtual bool sendRaw(const uint8_t* data, uint8_t len) {
        (void)data;
        (void)len;
        return false;
    }

    uint8_t brightness() const { return brightness_; }
    uint8_t colorTemp() const { return color_temp_; }

   protected:
    uint8_t brightness_ = 0;
    uint8_t color_temp_ = 50;
};

/**
 * @brief 空实现：模块未接时使用
 *
 * 仍然记录状态，便于上位机调试面板显示"指令已收到"，也避免上层到处判空。
 */
class NullLightDriver : public LightDriver {
   public:
    bool begin() override { return true; }
    bool present() const override { return false; }
    void setBrightness(uint8_t percent) override { brightness_ = clampPercent(percent); }
    void setColorTemp(uint8_t percent) override { color_temp_ = clampPercent(percent); }

   private:
    static uint8_t clampPercent(uint8_t v) { return v > 100 ? 100 : v; }
};

/**
 * @brief 串口调光模块（默认方案）
 *
 * 帧格式（占位，拿到模块手册后改 encode() 一处）：
 *   A5 5A 04 01 BRI CCT SUM      SUM = (0x01 + BRI + CCT) & 0xFF
 *
 * 为什么先按这个格式写：亮度 + 色温两字节是这类模块最常见的最小指令集，
 * 而 A5 5A 与 0x55 帧头不冲突（不会和机械臂的帧混在一起）。
 *
 * 若模块实际是"0~10V 调光 / PWM 输入"的恒流板，那它根本不吃串口，
 * 应该换一个 PwmLightDriver（LEDC 两路：暖白 + 冷白），接口不变。
 */
class UartLightDriver : public LightDriver {
   public:
    bool begin() override;
    bool present() const override { return present_; }
    void setBrightness(uint8_t percent) override;
    void setColorTemp(uint8_t percent) override;
    bool sendRaw(const uint8_t* data, uint8_t len) override;

   private:
    bool present_ = false;
    void encode(uint8_t brightness, uint8_t cct);
};

/** ESP32-C3 LampSerial，经 UART2 控制。普通渐变不等待串口回执。 */
class RingLightDriver : public LightDriver {
   public:
    bool begin() override;
    bool present() const override;
    void poll(uint32_t now) override;
    bool hasRing() const override { return true; }
    bool confirm(const char* mode, uint8_t brightness, uint8_t cct) override;
    void apply(uint8_t brightness, uint8_t cct) override;
    void setBrightness(uint8_t percent) override { apply(percent, color_temp_); }
    void setColorTemp(uint8_t percent) override { apply(brightness_, percent); }

   private:
    uint32_t nextId();
    bool send(uint32_t id, const char* mode, uint8_t brightness, uint8_t cct);
    uint32_t readAck();
    char mode_[10] = "custom";
    char reply_[24] = {};
    uint8_t used_ = 0;
    bool overflow_ = false;
    bool seen_ = false;
    uint32_t id_ = 0;
    uint32_t probe_ = 0;
    uint32_t last_probe_ = 0;
    uint32_t last_ack_ = 0;
};

/**
 * @brief I2C 调光模块（备选）
 *
 * 只做"能探测到从机就算在线"，寄存器映射等拿到手册再补。
 */
class I2cLightDriver : public LightDriver {
   public:
    explicit I2cLightDriver(uint8_t addr = 0x2C) : addr_(addr) {}
    bool begin() override;
    bool present() const override { return present_; }
    void setBrightness(uint8_t percent) override;
    void setColorTemp(uint8_t percent) override;

   private:
    uint8_t addr_;
    bool present_ = false;
    void writeReg(uint8_t reg, uint8_t value);
};

}  // namespace learm
