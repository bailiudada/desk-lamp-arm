#include "LightController.h"

#include <math.h>

namespace learm {

namespace {

/** 每 5ms 最多变化的百分比：100% 全程约 250ms，肉眼看是"缓缓亮起" */
constexpr uint8_t kRampStep = 2;
/** 渐变刷新周期 */
constexpr uint32_t kRampPeriodMs = 5;
/** 呼吸周期 */
constexpr float kBreathPeriodMs = 3000.0f;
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
    target_bri_ = brightness > 100 ? 100 : brightness;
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
    const bool leaving_scene = scene_ >= 0;
    scene_ = -1;
    target_bri_ = brightness > 100 ? 100 : brightness;
    target_cct_ = cct > 100 ? 100 : cct;
    if (leaving_scene) {
        // 灯板此时停在场景灯效上，立刻发一帧静态亮度/色温覆盖，避免等渐变却始终被场景顶着。
        out_bri_ = target_bri_;
        out_cct_ = target_cct_;
        push(out_bri_, out_cct_);
    }
}

void LightController::setScene(uint8_t modeId, uint8_t brightness) {
    if (!driver_ || modeId >= 8) return;
    const uint8_t bri = brightness > 100 ? 100 : brightness;
    if (scene_ == (int8_t)modeId && target_bri_ == bri) return;
    scene_ = (int8_t)modeId;
    target_bri_ = bri;
    out_bri_ = bri;
    flash_times_ = 0;
    driver_->setMode(modeId, bri);
}

bool LightController::preset(LightPreset p) {
    uint8_t b = 0, c = 0;
    if (!presetValues(p, &b, &c)) return false;  // Keep
    setTarget(b, c);
    return true;
}

void LightController::setBreathing(bool on) {
    if (breathing_ == on) return;
    breathing_ = on;
    breathe_ms_ = 0;
    // 关掉呼吸时不立刻把亮度拉回目标值：交给渐变去收敛。
    // 直接赋值会在退出待机、动作启动的瞬间看到一次亮度突跳。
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
            push(on ? target_bri_ : 0, target_cct_);
            return;
        }
    }

    /* ---- 2) 渐变：按固定斜率逼近目标 ---- */
    if (now - last_step_ms_ >= kRampPeriodMs) {
        last_step_ms_ = now;

        const uint8_t next_bri = approach(out_bri_, target_bri_, kRampStep);
        const uint8_t next_cct = approach(out_cct_, target_cct_, kRampStep);

        uint8_t bri = next_bri;
        uint8_t cct = next_cct;

        /* ---- 3) 呼吸叠加：只调制亮度，不改色温 ---- */
        if (breathing_ && target_bri_ > 0) {
            breathe_ms_ += kRampPeriodMs;
            const float phase = (float)(breathe_ms_ % (uint32_t)kBreathPeriodMs) / kBreathPeriodMs;
            const float wave = sinf(phase * 6.2831853f);  // -1..1
            const float scale = 0.86f + 0.14f * wave;     // 0.72..1.00，避免完全熄灭
            bri = (uint8_t)(next_bri * scale);
        }

        if (bri != out_bri_ || cct != out_cct_) push(bri, cct);
    }
}

}  // namespace learm
