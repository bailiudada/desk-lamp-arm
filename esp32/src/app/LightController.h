/**
 * @file LightController.h
 * @brief 灯光控制：平滑过渡 / 预设 / 呼吸 / 提醒闪烁
 *
 * hal::LightDriver 只负责"把亮度色温写进模块"，是即时动作。台灯真正需要的是
 * 渐变和呼吸——直接跳变会看到明显的台阶，显得廉价。这一层做两件事：
 *   1. 把目标值按固定斜率逼近，任何跳变都变成 ~300ms 的过渡
 *   2. 在渐变之上叠加"呼吸"和"闪烁"两种调制，后者给驼背提醒用
 *
 * 呼吸/闪烁不改目标值，只改这一帧实际下发的值。所以收到新的预设时，
 * 呼吸会自动在新基准上继续，不需要重新配置。
 */
#pragma once

#include <stdint.h>

#include "../hal/LightDriver.h"
#include "LightPreset.h"

namespace learm {

class LightController {
   public:
    void begin(LightDriver* driver, uint8_t brightness, uint8_t cct);

    /** 每 5ms 调一次；内部按时间判断是否该下发，多调不会更费总线 */
    void update(uint32_t now);

    /** 直接给数值目标 */
    void setTarget(uint8_t brightness, uint8_t cct);

    /** 场景灯效（0..7 对应灯板 kModes）；灯板自己播动画，主控不再覆盖亮度帧 */
    void setScene(uint8_t modeId, uint8_t brightness);
    int8_t scene() const { return scene_; }

    /** 按预设切换；Keep 不产生任何变化 */
    bool preset(LightPreset p);

    /** 待机呼吸（幅度 ±28%，周期 3s） */
    void setBreathing(bool on);
    bool breathing() const { return breathing_; }

    /** 提醒闪烁：亮灭 n 次后恢复（用于驼背提醒的第一下"招呼"） */
    void flash(uint8_t times);

    uint8_t targetBrightness() const { return target_bri_; }
    uint8_t targetColorTemp() const { return target_cct_; }
    uint8_t outputBrightness() const { return out_bri_; }
    bool present() const { return driver_ && driver_->present(); }

   private:
    LightDriver* driver_ = nullptr;
    uint8_t target_bri_ = 60;
    uint8_t target_cct_ = 40;
    uint8_t out_bri_ = 0;
    uint8_t out_cct_ = 40;

    bool breathing_ = false;
    uint32_t breathe_ms_ = 0;
    uint32_t flash_until_ms_ = 0;
    uint32_t flash_start_ms_ = 0;
    uint8_t flash_times_ = 0;
    uint32_t last_step_ms_ = 0;
    int8_t scene_ = -1;              // <0 表示静态亮度/色温模式

    void push(uint8_t bri, uint8_t cct);
};

}  // namespace learm
