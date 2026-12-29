#include "LightController.h"

namespace learm {

namespace {

// UART 9600 8N1 的 7 字节帧约需 7.3 ms。每两次主循环发一帧，保留原有渐变速率。
constexpr uint8_t kRampStep = 4;
constexpr uint32_t kRampPeriodMs = 10;
/** 闪烁：每次亮灭各 110ms */
constexpr uint32_t kFlashHalfMs = 110;

uint8_t approach(uint8_t current, uint8_t target, uint8_t step) {
    if (current < target) {
        const int v = current + step;
        return (uint8_t)(v > target ? target : v);
    }
    if (current > target) {
        const int v = current - step;
        return (uint8_t)(v < target ? target : v);
    }
    return current;
}

}  // namespace

void LightController::begin(LightDriver* driver, uint8_t brightness, uint8_t cct) {
    driver_ = driver;
    target_bri_ = brightness > brightnessMax() ? brightnessMax() : brightness;
    target_cct_ = cct > 100 ? 100 : cct;
    out_bri_ = 0;  // 上电从灭开始，避免接通瞬间闪一下
    out_cct_ = target_cct_;
    last_step_ms_ = 0;
    scene_ = -1;
    push(out_bri_, out_cct_);
}

void LightController::push(uint8_t bri, uint8_t cct) {
    out_bri_ = bri;
    out_cct_ = cct;
    if (driver_) driver_->apply(bri, cct);
}

void LightController::setTarget(uint8_t brightness, uint8_t cct) {
    if (brightness > brightnessMax() || cct > 100) return;
    const bool leaving_scene = scene_ >= 0;
    scene_ = -1;
    target_bri_ = brightness;
    target_cct_ = cct;
    if (leaving_scene) {
        // 灯板此时停在场景灯效上，立刻发一帧静态亮度/色温覆盖，避免等渐变却始终被场景顶着。
        out_bri_ = target_bri_;
        out_cct_ = target_cct_;
        push(out_bri_, out_cct_);
    }
}

void LightController::setScene(uint8_t modeId, uint8_t brightness) {
    if (!driver_ || modeId >= 8 || brightness > brightnessMax()) return;
    flash_times_ = 0;
    if (brightness == 0) {
        // 旧灯板也认识静态关灯帧，避免固定亮度场景在 0 时仍点亮。
        scene_ = -1;
        target_bri_ = 0;
        push(0, target_cct_);
        return;
    }
    // C3 的呼吸和彩虹由灯板固定亮度，状态同步报告实际档位。
    uint8_t bri = brightness;
    if (modeId == 3) bri = 35;
    if (modeId == 4) bri = 60;
    if (scene_ == (int8_t)modeId && target_bri_ == bri) return;
    scene_ = (int8_t)modeId;
    target_bri_ = bri;
    out_bri_ = bri;
    driver_->setMode(modeId, bri);
}

bool LightController::preset(LightPreset p) {
    uint8_t b = 0, c = 0;
    if (!presetValues(p, &b, &c)) return false;  // Keep
    setTarget(b, c);
    return true;
}

void LightController::flash(uint8_t times) {
    if (times == 0) return;
    scene_ = -1;  // 提醒闪烁是静态亮度帧，先退出灯板自播的场景灯效
    flash_times_ = times;
    flash_start_ms_ = 0;  // 由 update 里第一次调用填入当前时间
    flash_until_ms_ = 0;
}

void LightController::update(uint32_t now) {
    if (!driver_) return;
    if (scene_ >= 0) return;  // 场景灯效由灯板自己逐帧刷新，主控不要发亮度帧盖掉它

    /* ---- 1) 提醒闪烁优先：占用整帧输出，不再走渐变 ---- */
    if (flash_times_ > 0) {
        if (flash_start_ms_ == 0) {
            flash_start_ms_ = now;
            flash_until_ms_ = now + (uint32_t)flash_times_ * 2 * kFlashHalfMs;
        }
        if (now >= flash_until_ms_) {
            flash_times_ = 0;
            flash_start_ms_ = 0;
            push(target_bri_, target_cct_);
        } else {
            const uint32_t elapsed = now - flash_start_ms_;
            const bool on = ((elapsed / kFlashHalfMs) % 2) == 0;
            const uint8_t bri = on ? target_bri_ : 0;
            if (bri != out_bri_ || target_cct_ != out_cct_) push(bri, target_cct_);
            return;
        }
    }

    /* ---- 2) 渐变：按固定斜率逼近目标 ---- */
    if (now - last_step_ms_ >= kRampPeriodMs) {
        last_step_ms_ = now;

        const uint8_t next_bri = approach(out_bri_, target_bri_, kRampStep);
        const uint8_t next_cct = approach(out_cct_, target_cct_, kRampStep);

        if (next_bri != out_bri_ || next_cct != out_cct_) push(next_bri, next_cct);
    }
}

}  // namespace learm
