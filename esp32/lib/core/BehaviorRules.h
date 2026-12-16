/**
 * @file BehaviorRules.h
 * @brief 行为状态机 + 联动规则（纯 C++，不依赖 Arduino）
 *
 * 输入是"视觉/语音那边发生了什么"，输出是"机械臂该播什么动作、灯该切什么档、
 * 要不要让上位机说一句话"。本层不碰舵机、不碰串口，所以可以单独跑单元测试：
 * 驼背冷却、模式优先级、超时回落这些逻辑靠实机试错太慢，必须能在 PC 上秒验。
 *
 * 模式（优先级从高到低）：
 *   Manual  手动：只认显式命令，视觉事件一律忽略（标定/演示时必须能按住它）
 *   Alert   驼背提醒：视觉报告姿态异常后进入，保持一段时间后自动回落
 *   Talk    语音交互：收到语音意图后进入，一段时间无新意图则回落
 *   Follow  跟随照物：视觉每帧给目标点，灯跟着照
 *   Idle    待机：桌宠行为（呼吸、东张西望、点头）
 *
 * 联动规则表（这就是"视觉→机械臂/灯光"的全部业务逻辑）：
 *   事件            条件              动作      灯光          语音
 *   驼背            冷却已过          alert     Alert→WarmMid 提醒坐直
 *   驼背            冷却未过          —         WarmMid       —
 *   姿态恢复        处于 Alert        nod       Neutral       —
 *   看到物品        处于 Follow       —(定点)   Focus         —
 *   物品丢失        处于 Follow       look_c    Neutral       —
 *   语音意图        任意非 Manual     nod       Neutral       —
 *   语音结束        处于 Talk         —         Neutral       —
 *   长时间空闲      Idle 且机械臂闲   轮播桌宠   Night/Keep    —
 */
#pragma once

#include <stdint.h>

#include "Kinematics.h"
#include "LightPreset.h"

namespace learm {

enum class Mode : uint8_t {
    Manual = 0,
    Idle = 1,
    Follow = 2,
    Alert = 3,
    Talk = 4,
};

const char* modeText(Mode m);

/** 解析模式名（idle/follow/alert/talk/manual），失败返回 false */
bool parseMode(const char* text, Mode* out);

enum class EventType : uint8_t {
    None = 0,
    ObjectSeen = 1,   // v1..v3 = 目标点 x,y,z（cm）
    ObjectLost = 2,
    Hunchback = 3,    // v1 = 严重程度 0..1
    PostureOk = 4,
    VoiceIntent = 5,  // v1 = 置信度 0..1
    VoiceEnd = 6,
};

const char* eventText(EventType t);
bool parseEvent(const char* text, EventType* out);

/** 规则输出：一轮决策要做的事，字段为默认值表示"这一项不动" */
struct RuleOutput {
    const char* action = nullptr;               // 动作名，见 ActionLibrary
    LightPreset light = LightPreset::Keep;      // 灯光预设
    bool has_pose = false;                      // 是否要求直接照某个世界坐标
    WorldPose pose;
    const char* say = nullptr;                  // 让上位机 TTS 播报的固定句
    bool mode_changed = false;                  // 本轮是否发生了模式切换
};

class BehaviorRules {
   public:
    void begin(uint32_t now);

    /** 显式切模式（上位机 / 串口命令） */
    void setMode(Mode m, uint32_t now);

    Mode mode() const { return mode_; }

    /** 驼背提醒的最小间隔，防止 30fps 的视觉流把动作刷成抽搐 */
    void setAlertCooldown(uint32_t ms) { alert_cooldown_ms_ = ms; }
    uint32_t alertCooldown() const { return alert_cooldown_ms_; }

    /** 空闲桌宠动作的间隔 */
    void setIdleInterval(uint32_t ms) { idle_interval_ms_ = ms; }
    uint32_t idleInterval() const { return idle_interval_ms_; }

    /**
     * 空闲桌宠动作（呼吸/点头/左右看/叹气）总开关。
     * 默认关闭：调试坐标、标定时手臂必须真静止，3° 呼吸起伏会被误判成抖动。
     * 动作库代码保留不删，想恢复桌宠感时显式打开即可；灯光呼吸不受此开关影响。
     */
    void setIdleGesturesEnabled(bool on) { idle_gestures_enabled_ = on; }
    bool idleGesturesEnabled() const { return idle_gestures_enabled_; }

    /** 累计触发过多少次驼背提醒（上位机统计"今天被提醒几次"用） */
    uint32_t alertCount() const { return alert_count_; }
    uint32_t lastActivity() const { return last_activity_ms_; }

    /**
     * @brief 处理一个外部事件
     * @return true 表示 out 里有需要执行的东西
     */
    bool handle(EventType type, float v1, float v2, float v3, uint32_t now, RuleOutput* out);

    /**
     * @brief 周期调用：模式超时回落 + 空闲桌宠行为
     * @param arm_idle    机械臂当前是否静止
     * @param action_busy 动作队列是否在播
     */
    bool tick(uint32_t now, bool arm_idle, bool action_busy, RuleOutput* out);

   private:
    Mode mode_ = Mode::Idle;
    uint32_t mode_since_ms_ = 0;
    uint32_t alert_until_ms_ = 0;
    uint32_t talk_until_ms_ = 0;
    uint32_t last_alert_ms_ = 0;
    uint32_t last_activity_ms_ = 0;
    uint32_t last_gesture_ms_ = 0;
    uint32_t alert_count_ = 0;
    uint8_t gesture_index_ = 0;
    bool alerted_once_ = false;  // 上电后是否已经真正提醒过（决定冷却是否生效）
    bool idle_gestures_enabled_ = false;  // 默认关：调试/标定时手臂保持静止

    uint32_t alert_cooldown_ms_ = 60000;   // 驼背提醒冷却 60s
    uint32_t alert_hold_ms_ = 30000;       // 进入 Alert 后保持 30s
    uint32_t talk_hold_ms_ = 20000;        // 语音交互保持 20s
    uint32_t idle_interval_ms_ = 22000;    // 桌宠动作间隔 22s

    void enter(Mode m, uint32_t now);
};

}  // namespace learm
