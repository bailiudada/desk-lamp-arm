/**
 * @file ActionLibrary.h
 * @brief 命名动作库（纯 C++，可在 PC 上测试）
 *
 * 为什么用关节角而不是世界坐标描述动作：
 *   桌宠动作（点头、摇头、歪头）本质是"关节动一下"，没有"照到桌面哪一点"的语义。
 *   如果写成世界坐标，就必须过逆解，而逆解在可达空间边缘会失败——动作库不应该
 *   因为标定误差就突然播不出来。关节角一定落在软限位内，播得出来。
 *   需要"照到某点"的业务（视觉联动）走 ArmController::moveWorld 那条路，不经动作库。
 *
 * 一个 Action 是一串关键帧（steps）：每帧给目标关节角、运动时长、到位后的停留时长，
 * 以及到达该帧时要切换的灯光预设（Keep = 不改）。
 *
 * 注意 shoulder 的语义：0° = 手臂水平前伸，90° = 竖直向上。灯照桌面时 shoulder 要小。
 */
#pragma once

#include <stdint.h>

#include "Kinematics.h"
#include "LightPreset.h"

namespace learm {

struct ActionStep {
    JointAngles joints;
    uint16_t duration_ms = 600;  // 运动时长
    uint16_t hold_ms = 0;        // 到位后停留
    LightPreset light = LightPreset::Keep;
};

struct Action {
    const char* name;   // 短名，≤ 9 字符（协议里按定长传）
    const char* label;  // 中文说明，打印用
    const ActionStep* steps;
    uint8_t count;
    bool loop;  // true: 播完回到第一帧（呼吸/待机用），由调用方决定何时停
};

/** 动作总数 */
uint8_t actionCount();

/** 按下标取动作，越界返回 nullptr */
const Action* actionAt(uint8_t index);

/** 按名字取动作（大小写敏感，全是小写），未找到返回 nullptr */
const Action* findAction(const char* name);

/** 打印一行动作表（不依赖 Arduino，用回调输出，便于测试与固件复用） */
void forEachAction(void (*visit)(const Action&, void* ctx), void* ctx);

}  // namespace learm
