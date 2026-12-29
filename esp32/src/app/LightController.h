/**
 * @file LightController.h
 * @brief 灯光控制：平滑过渡 / 预设 / 呼吸 / 提醒闪烁
 *
 * 主控处理常亮渐变和提醒闪烁。呼吸场景由灯板播放，设置亮度色温时退出。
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

    /** 亮度 0..brightnessMax()，色温 0..100 */
    void setTarget(uint8_t brightness, uint8_t cct);

    /** 场景灯效（0..7 对应灯板 kModes）；灯板自己播动画，主控不再覆盖亮度帧 */
    void setScene(uint8_t modeId, uint8_t brightness);
    int8_t scene() const { return scene_; }

    /** 按预设切换；Keep 不产生任何变化 */
    bool preset(LightPreset p);

    bool breathing() const { return scene_ == 3; }  // lightmode breath

    /** 提醒闪烁：亮灭 n 次后恢复（用于驼背提醒的第一下"招呼"） */
    void flash(uint8_t times);

    uint8_t brightnessMax() const { return driver_ ? driver_->brightnessMax() : 100; }
    uint8_t targetBrightness() const { return target_bri_; }
    uint8_t targetColorTemp() const { return target_cct_; }
    uint8_t outputBrightness() const { return out_bri_; }
    uint8_t outputColorTemp() const { return out_cct_; }
    bool present() const { return driver_ && driver_->present(); }

   private:
    LightDriver* driver_ = nullptr;
    uint8_t target_bri_ = 60;
    uint8_t target_cct_ = 40;
    uint8_t out_bri_ = 0;
    uint8_t out_cct_ = 40;

    uint32_t flash_until_ms_ = 0;
    uint32_t flash_start_ms_ = 0;
    uint8_t flash_times_ = 0;
    uint32_t last_step_ms_ = 0;
    int8_t scene_ = -1;              // <0 表示静态亮度/色温模式

    void push(uint8_t bri, uint8_t cct);
};

}  // namespace learm
