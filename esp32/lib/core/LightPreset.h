/**
 * @file LightPreset.h
 * @brief 灯光预设表（纯 C++）
 *
 * 业务层不直接给"亮度 63、色温 27"这种数字，而是给"暖光/中性/专注"这类语义，
 * 具体数值集中在这张表里改。这样调光曲线只影响一处，动作库和联动规则都不用动。
 *
 * 数值约定：
 *   brightness 0..100，0 = 灭
 *   colorTemp  0..100，0 = 最暖，100 = 最冷
 *
 * 台灯场景的经验值：
 *   - 夜里看屏幕，色温太高会刺眼，所以 Night/Warm 档色温压到 20~30
 *   - 提醒驼背用"暖光 + 低亮度"，是安抚而不是报警
 *   - 照桌面找东西才上 90% 亮度的冷白，让字迹对比度最高
 */
#pragma once

#include <stdint.h>

namespace learm {

enum class LightPreset : uint8_t {
    Keep = 0,  // 不改动当前灯光（动作中间步骤用）
    Off,
    Night,     // 起夜/微光
    WarmLow,   // 暖光低亮：陪聊、安抚
    WarmMid,   // 暖光中亮：驼背提醒
    Neutral,   // 中性：日常
    Focus,     // 冷白高亮：找东西、写字
    Alert,     // 呼吸闪烁用的基准（由 LightController 叠正弦）
};

/**
 * @brief 取预设对应的亮度/色温
 * @return false 表示 Keep（调用方应保持当前输出），此时不写 out 参数
 */
inline bool presetValues(LightPreset p, uint8_t* brightness, uint8_t* cct) {
    uint8_t b = 0, c = 50;
    switch (p) {
        case LightPreset::Keep:     return false;
        case LightPreset::Off:      b = 0;   c = 50; break;
        case LightPreset::Night:    b = 8;   c = 20; break;
        case LightPreset::WarmLow:  b = 30;  c = 15; break;
        case LightPreset::WarmMid:  b = 55;  c = 25; break;
        case LightPreset::Neutral:  b = 70;  c = 50; break;
        case LightPreset::Focus:    b = 95;  c = 80; break;
        case LightPreset::Alert:    b = 45;  c = 10; break;
    }
    if (brightness) *brightness = b;
    if (cct) *cct = c;
    return true;
}

/** 预设名（文本命令与上位机列表用） */
inline const char* presetName(LightPreset p) {
    switch (p) {
        case LightPreset::Keep:    return "keep";
        case LightPreset::Off:     return "off";
        case LightPreset::Night:   return "night";
        case LightPreset::WarmLow: return "warm-low";
        case LightPreset::WarmMid: return "warm-mid";
        case LightPreset::Neutral: return "neutral";
        case LightPreset::Focus:   return "focus";
        case LightPreset::Alert:   return "alert";
    }
    return "?";
}

}  // namespace learm
