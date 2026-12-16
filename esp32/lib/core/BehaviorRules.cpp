#include "BehaviorRules.h"

#include <string.h>

namespace learm {

namespace {

/** 空闲时轮播的小动作。第一个是呼吸，让待机不至于死寂 */
const char* const kIdleGestures[] = {"breathe", "look_l", "nod", "look_r", "sigh"};
constexpr uint8_t kIdleGestureCount = sizeof(kIdleGestures) / sizeof(kIdleGestures[0]);

/** 照物时的默认光轴俯角：桌面照明取 -60°，比垂直照下去更像台灯 */
constexpr float kFollowPitchDeg = -60.0f;

}  // namespace

const char* modeText(Mode m) {
    switch (m) {
        case Mode::Manual: return "manual";
        case Mode::Idle:   return "idle";
        case Mode::Follow: return "follow";
        case Mode::Alert:  return "alert";
        case Mode::Talk:   return "talk";
    }
    return "?";
}

bool parseMode(const char* text, Mode* out) {
    if (!text || !out) return false;
    if (!strcmp(text, "manual")) { *out = Mode::Manual; return true; }
    if (!strcmp(text, "idle"))   { *out = Mode::Idle;   return true; }
    if (!strcmp(text, "follow")) { *out = Mode::Follow; return true; }
    if (!strcmp(text, "alert"))  { *out = Mode::Alert;  return true; }
    if (!strcmp(text, "talk"))   { *out = Mode::Talk;   return true; }
    return false;
}

const char* eventText(EventType t) {
    switch (t) {
        case EventType::None:       return "none";
        case EventType::ObjectSeen: return "object";
        case EventType::ObjectLost: return "lost";
        case EventType::Hunchback:  return "hunch";
        case EventType::PostureOk:  return "posture";
        case EventType::VoiceIntent:return "voice";
        case EventType::VoiceEnd:   return "voiceend";
    }
    return "?";
}

bool parseEvent(const char* text, EventType* out) {
    if (!text || !out) return false;
    if (!strcmp(text, "object"))   { *out = EventType::ObjectSeen;  return true; }
    if (!strcmp(text, "lost"))     { *out = EventType::ObjectLost;  return true; }
    if (!strcmp(text, "hunch"))    { *out = EventType::Hunchback;   return true; }
    if (!strcmp(text, "posture"))  { *out = EventType::PostureOk;   return true; }
    if (!strcmp(text, "voice"))    { *out = EventType::VoiceIntent; return true; }
    if (!strcmp(text, "voiceend")) { *out = EventType::VoiceEnd;    return true; }
    return false;
}

void BehaviorRules::begin(uint32_t now) {
    mode_ = Mode::Idle;
    mode_since_ms_ = now;
    last_activity_ms_ = now;
    last_gesture_ms_ = now;
    last_alert_ms_ = 0;
    alert_until_ms_ = 0;
    talk_until_ms_ = 0;
    alert_count_ = 0;
    gesture_index_ = 0;
    alerted_once_ = false;
}

void BehaviorRules::enter(Mode m, uint32_t now) {
    if (mode_ == m) return;
    mode_ = m;
    mode_since_ms_ = now;
}

void BehaviorRules::setMode(Mode m, uint32_t now) {
    enter(m, now);
    last_activity_ms_ = now;
    if (m == Mode::Alert) alert_until_ms_ = now + alert_hold_ms_;
    if (m == Mode::Talk) talk_until_ms_ = now + talk_hold_ms_;
}

bool BehaviorRules::handle(EventType type, float v1, float v2, float v3, uint32_t now,
                           RuleOutput* out) {
    if (!out) return false;
    *out = RuleOutput{};
    if (type == EventType::None) return false;

    // 手动模式下视觉/语音一律不抢控制权：标定时最怕手臂被识别结果带跑
    if (mode_ == Mode::Manual) return false;

    last_activity_ms_ = now;

    switch (type) {
        case EventType::Hunchback: {
            // 第一次提醒不受冷却限制：上电后第一次驼背必须提醒，
            // 否则"开机 60 秒内驼背只调光不吭声"，用户会以为功能坏了。
            const bool cooled = !alerted_once_ || (now - last_alert_ms_ >= alert_cooldown_ms_);

            if (mode_ != Mode::Alert) {
                enter(Mode::Alert, now);
                out->mode_changed = true;
            }
            alert_until_ms_ = now + alert_hold_ms_;

            // 冷却期内只把光调暖，不再抬臂：视觉流每秒几十帧，每帧都播 alert
            // 会让手臂抖成筛子，而且第二次提醒本来就不该比第一次更响。
            if (!cooled) {
                out->light = LightPreset::WarmMid;
                return true;
            }

            last_alert_ms_ = now;
            alerted_once_ = true;
            ++alert_count_;
            out->action = "alert";
            out->light = LightPreset::Alert;
            out->say = "坐直一点，我把光调暖了";
            return true;
        }

        case EventType::PostureOk: {
            if (mode_ != Mode::Alert) return false;  // 本来就好好的，不必庆祝
            enter(Mode::Idle, now);
            alert_until_ms_ = 0;
            out->mode_changed = true;
            out->action = "nod";
            out->light = LightPreset::Neutral;
            out->say = "这样就对了";
            return true;
        }

        case EventType::ObjectSeen: {
            // 只有在 Follow 模式下才跟着照；否则会把用户在手动摆位时的手拽回来
            if (mode_ != Mode::Follow) return false;
            out->has_pose = true;
            out->pose.x = v1;
            out->pose.y = v2;
            out->pose.z = v3;
            out->pose.pitch = kFollowPitchDeg;
            out->light = LightPreset::Focus;
            return true;
        }

        case EventType::ObjectLost: {
            if (mode_ != Mode::Follow) return false;
            out->action = "look_c";
            out->light = LightPreset::Neutral;
            return true;
        }

        case EventType::VoiceIntent: {
            if (mode_ != Mode::Talk) {
                enter(Mode::Talk, now);
                out->mode_changed = true;
            }
            talk_until_ms_ = now + talk_hold_ms_;
            out->action = "nod";  // 听到话先应一声，比什么都不做强
            out->light = LightPreset::Neutral;
            return true;
        }

        case EventType::VoiceEnd: {
            if (mode_ != Mode::Talk) return false;
            enter(Mode::Idle, now);
            talk_until_ms_ = 0;
            out->mode_changed = true;
            out->light = LightPreset::Neutral;
            return true;
        }

        default:
            return false;
    }
}

bool BehaviorRules::tick(uint32_t now, bool arm_idle, bool action_busy, RuleOutput* out) {
    if (!out) return false;
    *out = RuleOutput{};

    // 模式超时回落：Alert / Talk 都是"临时模式"，没人再提就该回待机
    if (mode_ == Mode::Alert && alert_until_ms_ != 0 && now >= alert_until_ms_) {
        enter(Mode::Idle, now);
        alert_until_ms_ = 0;
        out->mode_changed = true;
        out->light = LightPreset::Neutral;
        return true;
    }
    if (mode_ == Mode::Talk && talk_until_ms_ != 0 && now >= talk_until_ms_) {
        enter(Mode::Idle, now);
        talk_until_ms_ = 0;
        out->mode_changed = true;
        out->light = LightPreset::Neutral;
        return true;
    }

    if (mode_ != Mode::Idle) return false;
    if (!idle_gestures_enabled_) return false;   // 默认关：手臂静止，不受桌宠动作干扰
    if (!arm_idle || action_busy) return false;  // 正在动就别插队
    if (now - last_gesture_ms_ < idle_interval_ms_) return false;

    last_gesture_ms_ = now;
    out->action = kIdleGestures[gesture_index_ % kIdleGestureCount];
    ++gesture_index_;
    return true;
}

}  // namespace learm
