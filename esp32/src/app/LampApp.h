/**
 * @file LampApp.h
 * @brief 应用层组合根：把运动、灯光、动作、规则、网络、参数装配成一台台灯
 *
 * 分层边界：
 *   CommandService（协议解析）
 *          │  只调用下面这些语义化接口，不碰舵机/逆解/规则表
 *          ▼
 *      LampApp  ← 本层：唯一知道"台灯/桌宠该有什么行为"的地方
 *          │
 *   ArmController · LightController · ActionRunner · BehaviorRules · NetLink · ConfigStore
 *          │
 *       HAL（BusServo / LightDriver）
 *
 * 为什么要有这一层：如果没有它，CommandService 就得同时持有六个对象、自己判断
 * "先停动作再走位""驼背要闪两下灯"这类业务，协议层会迅速变成一坨。
 * 现在换协议（串口→MQTT→BLE）只要换 CommandService，业务一行不用动。
 */
#pragma once

#include <Arduino.h>

#include "../core/BehaviorRules.h"
#include "ActionRunner.h"
#include "ArmController.h"
#include "ConfigStore.h"
#include "EventReporter.h"
#include "LightController.h"
#include "../comm/NetLink.h"

namespace learm {

class LampApp {
   public:
    LampApp(BusServo* bus, LightDriver* light_driver);

    /** 上电初始化：读参数 → 初始化硬件 → 对齐软位姿 → 起网络 */
    void begin();

    /** 周期调用（5ms）：网络、灯光、动作、规则、运动状态机 */
    void update(uint32_t now);

    /** 事件播报/日志出口（串口 + TCP） */
    void setLog(Print* log) {
        log_ = log;
        events_.setOut(log);  // EVT 和人类可读日志走同一个出口，两边看到的一致
    }

    /* ---------------- 运动指令 ---------------- */

    /** 世界坐标运动。会先停掉正在播的动作，避免被 BUSY 拒绝 */
    ArmResult moveWorld(const WorldPose& target, uint16_t duration_ms = 0);
    ArmResult moveJoints(const JointAngles& target, uint16_t duration_ms = 0);
    void stop();

    /* ---------------- 动作与行为 ---------------- */

    bool playAction(const char* name);
    bool setMode(Mode mode);
    Mode mode() const { return rules_.mode(); }

    /**
     * @brief 投递视觉/语音事件，由规则层决定怎么响应
     * @return true 表示产生了实际动作/灯光变化
     */
    bool postEvent(EventType type, float v1 = 0.0f, float v2 = 0.0f, float v3 = 0.0f);

    /* ---------------- 灯光 ---------------- */

    void setLight(uint8_t brightness, uint8_t cct);
    bool lightPreset(LightPreset p) { return light_.preset(p); }

    /* ---------------- 参数 ---------------- */

    PersistentConfig& config() { return cfg_; }
    bool configureLink4(float cm);
    bool setTrim(uint8_t axis, float deg);
    bool saveConfig();
    bool resetConfig();

    /* ---------------- 访问器（协议层查询/调试用） ---------------- */

    ArmController& arm() { return arm_; }
    LightController& light() { return light_; }
    ActionRunner& actions() { return actions_; }
    BehaviorRules& rules() { return rules_; }
    NetLink& net() { return net_; }
    EventReporter& events() { return events_; }
    BusServo* bus() { return bus_; }
    bool configLoaded() const { return cfg_loaded_; }

   private:
    BusServo* bus_ = nullptr;
    LightDriver* light_driver_ = nullptr;
    Print* log_ = nullptr;

    ArmController arm_;
    LightController light_;
    ActionRunner actions_;
    BehaviorRules rules_;
    NetLink net_;
    ConfigStore store_;
    PersistentConfig cfg_;
    EventReporter events_;
    bool cfg_loaded_ = false;

    /**
     * 上电同步失败后的自愈重试时刻（millis）。
     * boot 窗口内舵机可能还在自检，6 次都失败就保持"位姿未知"；
     * 只要空闲就继续低频回读，直到 pose_known=true，不再需要手动 sync。
     */
    uint32_t next_sync_retry_ms_ = 0;

    /* 状态迁移检测：EVT 只在"变了"的时候发，所以要记住上一拍的值 */
    bool prev_arm_busy_ = false;
    bool prev_action_busy_ = false;
    uint32_t prev_action_done_ = 0;         // 用来区分"播完"和"被打断"
    const char* playing_action_ = nullptr;  // 动作播完后要报名字，停下时 cur_ 已被清空
    Mode prev_mode_ = Mode::Idle;
    char prev_net_[48] = {0};

    void applyConfigToHardware();
    void applyRuleOutput(const RuleOutput& out, uint32_t now);
    void notify(const char* fmt, ...);

    /** 检查状态迁移并上报 EVT（每拍调一次，位置很关键，见 .cpp 注释） */
    void reportArmTransition();
    void reportActionTransition();
    void reportNetTransition();
};

}  // namespace learm
