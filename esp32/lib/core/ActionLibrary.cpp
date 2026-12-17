#include "ActionLibrary.h"

#include <string.h>

namespace learm {

namespace {

/* ---------- 常用基准姿态 ---------- */

/** 日常站姿：手臂半抬，灯头略朝前上（肩 75° 约等于抬臂 75°，肘部收回一点） */
constexpr JointAngles kRest = {0.0f, 75.0f, -35.0f, 0.0f};

/* ---------- 动作定义 ---------- */

constexpr ActionStep kHomeSteps[] = {
    {{0.0f, 90.0f, -45.0f, 0.0f}, 1800, 200, LightPreset::Neutral},
};

/** 点头：肩下压 + 灯头俯仰下点，pitch 从 40° 压到 14°，幅度足够肉眼看清 */
constexpr ActionStep kNodSteps[] = {
    {{0.0f, 62.0f, -22.0f, -26.0f}, 520, 120, LightPreset::Keep},
    {kRest, 520, 100, LightPreset::Keep},
    {{0.0f, 62.0f, -22.0f, -26.0f}, 520, 120, LightPreset::Keep},
    {kRest, 520, 0, LightPreset::Keep},
};

/** 摇头：底座左右 ±30°，腕部反向一点点，避免灯头看起来是"整体平移" */
constexpr ActionStep kShakeSteps[] = {
    {{30.0f, 75.0f, -35.0f, 0.0f}, 560, 80, LightPreset::Keep},
    {{-30.0f, 75.0f, -35.0f, 0.0f}, 760, 80, LightPreset::Keep},
    {kRest, 520, 0, LightPreset::Keep},
};

constexpr ActionStep kLookLeftSteps[] = {
    {{52.0f, 78.0f, -38.0f, 0.0f}, 1000, 420, LightPreset::Keep},
};

constexpr ActionStep kLookRightSteps[] = {
    {{-52.0f, 78.0f, -38.0f, 0.0f}, 1000, 420, LightPreset::Keep},
};

constexpr ActionStep kLookCenterSteps[] = {
    {kRest, 800, 0, LightPreset::Keep},
};

/**
 * 驼背提醒：抬臂抬头（肩 108°、光轴朝前上），把光打在人脸上而不是桌面，
 * 再用暖光低亮。目的是"引起注意"而不是"刺眼"。
 */
constexpr ActionStep kAlertSteps[] = {
    {{0.0f, 108.0f, -68.0f, -10.0f}, 780, 400, LightPreset::Alert},
    {{0.0f, 98.0f, -56.0f, -6.0f}, 650, 200, LightPreset::WarmMid},
    {{0.0f, 88.0f, -45.0f, 0.0f}, 850, 0, LightPreset::Keep},
};

/** 打招呼：先转向 +24° 抬臂，再摆到 -18° 停一下，最后回位 */
constexpr ActionStep kGreetSteps[] = {
    {{24.0f, 104.0f, -64.0f, -8.0f}, 900, 480, LightPreset::Neutral},
    {{-18.0f, 96.0f, -55.0f, -6.0f}, 700, 420, LightPreset::Keep},
    {{18.0f, 100.0f, -60.0f, -7.0f}, 650, 280, LightPreset::Keep},
    {kRest, 900, 0, LightPreset::Keep},
};

/** 叹气：整条臂明显垂下去，灯转夜灯档 */
constexpr ActionStep kSighSteps[] = {
    {{0.0f, 48.0f, -16.0f, -6.0f}, 1300, 650, LightPreset::Night},
};

/** 休眠：收到最紧的姿态并关灯 */
constexpr ActionStep kSleepSteps[] = {
    {{0.0f, 32.0f, -10.0f, 2.0f}, 1500, 0, LightPreset::Off},
};

/** 呼吸待机：肩部 9° 起伏，肉眼能看到灯头缓缓抬起再落下 */
constexpr ActionStep kBreatheSteps[] = {
    {{0.0f, 84.0f, -40.0f, 4.0f}, 2600, 350, LightPreset::Night},
    {kRest, 2600, 0, LightPreset::Keep},
};

/** 照桌面近处：肩压低、光轴俯角约 -18°，适合"指一下桌上的东西" */
constexpr ActionStep kNearSteps[] = {
    {{0.0f, 32.0f, -35.0f, -15.0f}, 1000, 800, LightPreset::Focus},
};

constexpr Action kActions[] = {
    {"home", "回零点", kHomeSteps, (uint8_t)(sizeof(kHomeSteps) / sizeof(ActionStep)), false},
    {"nod", "点头应声", kNodSteps, (uint8_t)(sizeof(kNodSteps) / sizeof(ActionStep)), false},
    {"shake", "摇头否定", kShakeSteps, (uint8_t)(sizeof(kShakeSteps) / sizeof(ActionStep)), false},
    {"look_l", "向左看", kLookLeftSteps, (uint8_t)(sizeof(kLookLeftSteps) / sizeof(ActionStep)), false},
    {"look_r", "向右看", kLookRightSteps, (uint8_t)(sizeof(kLookRightSteps) / sizeof(ActionStep)), false},
    {"look_c", "回正前方", kLookCenterSteps, (uint8_t)(sizeof(kLookCenterSteps) / sizeof(ActionStep)), false},
    {"alert", "驼背提醒", kAlertSteps, (uint8_t)(sizeof(kAlertSteps) / sizeof(ActionStep)), false},
    {"greet", "打招呼", kGreetSteps, (uint8_t)(sizeof(kGreetSteps) / sizeof(ActionStep)), false},
    {"sigh", "低头叹气", kSighSteps, (uint8_t)(sizeof(kSighSteps) / sizeof(ActionStep)), false},
    {"sleep", "收臂休眠", kSleepSteps, (uint8_t)(sizeof(kSleepSteps) / sizeof(ActionStep)), false},
    {"breathe", "呼吸待机", kBreatheSteps, (uint8_t)(sizeof(kBreatheSteps) / sizeof(ActionStep)), true},
    {"near", "照桌面近处", kNearSteps, (uint8_t)(sizeof(kNearSteps) / sizeof(ActionStep)), false},
};

constexpr uint8_t kActionCount = (uint8_t)(sizeof(kActions) / sizeof(Action));

}  // namespace

uint8_t actionCount() { return kActionCount; }

const Action* actionAt(uint8_t index) {
    if (index >= kActionCount) return nullptr;
    return &kActions[index];
}

const Action* findAction(const char* name) {
    if (!name || !*name) return nullptr;
    for (uint8_t i = 0; i < kActionCount; ++i) {
        if (strcmp(kActions[i].name, name) == 0) return &kActions[i];
    }
    return nullptr;
}

void forEachAction(void (*visit)(const Action&, void* ctx), void* ctx) {
    if (!visit) return;
    for (uint8_t i = 0; i < kActionCount; ++i) visit(kActions[i], ctx);
}

}  // namespace learm
