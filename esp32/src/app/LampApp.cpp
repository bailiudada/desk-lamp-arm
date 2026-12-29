#include "LampApp.h"

#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#include "../BoardConfig.h"

namespace learm {

namespace {
/** 上电对齐软位姿的重试次数：舵机自检期间总线不回包 */
constexpr uint8_t kBootSyncRetries = 6;
constexpr uint16_t kBootSyncGapMs = 250;

/**
 * boot 窗口失败后的自愈重试间隔（毫秒）。
 * 舵机自检可能比 6×250ms=1.5s 更慢，甚至要几秒才回包；
 * 空闲时继续低频重试，直到回读成功——这样上电后不需要手动 sync。
 * 只在手臂与动作队列都空闲时回读，不占用运动中的总线。
 */
constexpr uint16_t kLateSyncGapMs = 1000;

/** 这些返回值属于"真失败"，要上报 EVT fault；Busy/Accepted 是正常流程 */
bool isFault(ArmResult r) {
    return r == ArmResult::NotReady || r == ArmResult::OutOfReach ||
           r == ArmResult::LimitViolation || r == ArmResult::InvalidArg;
}
}  // namespace

LampApp::LampApp(BusServo* bus, LightDriver* light_driver)
    : bus_(bus), light_driver_(light_driver), arm_(bus), actions_(&arm_, &light_) {}

void LampApp::begin() {
    events_.setOut(log_);

    /* ---- 1) 参数：先读 Flash，再初始化硬件，这样 L4/trim 一开始就是标定值 ---- */
    if (store_.begin()) {
        cfg_loaded_ = store_.load(cfg_);
    }
    applyConfigToHardware();

    /* ---- 2) 硬件 ---- */
    arm_.begin();
    // 必须先 begin 灯光驱动：UART2 在这里初始化并把 present_ 置位，
    // 之前漏掉这一句导致 light 永远报 NOT CONNECTED、灯板收不到任何帧。
    if (light_driver_) light_driver_->begin();
    light_.begin(light_driver_, cfg_.light_bri, cfg_.light_cct);
    cfg_.light_bri = light_.targetBrightness();
    cfg_.light_cct = light_.targetColorTemp();

    // 上电即上力矩：总线舵机默认卸载，不使能就能徒手掰动、断重力矩消失后下垂。
    // 必须在 sync 之前做——先让舵机握住当前位置，再回读，读到的是稳态位置。
    // 2..6 号（含已拆的夹爪位，使能无害）；1 号夹爪已拆，跳过。
    if (bus_) {
        for (uint8_t id = 2; id <= 6; ++id) bus_->setTorque(id, true);
    }

    // 软位姿对齐实测；失败就保持"位姿未知"，后续运动强制下发绝对位置
    bool synced = false;
    for (uint8_t i = 0; i < kBootSyncRetries && !synced; ++i) {
        synced = arm_.syncFromHardware();
        if (!synced) delay(kBootSyncGapMs);
    }
    notify("boot sync: %s  cfg=%s  L4=%.2fcm", synced ? "ok" : "failed",
           cfg_loaded_ ? "flash" : "default", link4());
    if (!synced) events_.emitf("fault", "%u NOT_SYNCED", (unsigned)ArmResult::NotReady);
    // 下一次自愈重试的时刻；成功后 update() 不再走这条支路
    next_sync_retry_ms_ = millis() + kLateSyncGapMs;

    /* ---- 3) 行为与网络 ---- */
    rules_.begin(millis());
    prev_mode_ = rules_.mode();
    prev_arm_busy_ = arm_.busy();
    prev_action_busy_ = actions_.busy();
    prev_action_done_ = actions_.doneCount();
    net_.begin(cfg_.ssid, cfg_.pass);
}

void LampApp::applyConfigToHardware() {
    // L4 决定可达空间，必须在任何逆解之前生效
    setLink4(cfg_.link4_cm);

    JointMapConfig& m = arm_.config().map;
    m.base.dir = cfg_.dir[0];
    m.base.trim_deg = cfg_.trim_deg[0];
    m.shoulder.dir = cfg_.dir[1];
    m.shoulder.trim_deg = cfg_.trim_deg[1];
    m.elbow.dir = cfg_.dir[2];
    m.elbow.trim_deg = cfg_.trim_deg[2];
    m.wrist.dir = cfg_.dir[3];
    m.wrist.trim_deg = cfg_.trim_deg[3];
}

void LampApp::notify(const char* fmt, ...) {
    if (!log_) return;
    char buf[160];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    log_->println(buf);
}

void LampApp::update(uint32_t now) {
    net_.poll(now);

    // 上电同步自愈：boot 窗口没赶上舵机自检时，空闲状态下每秒再试一次。
    // 必须在 arm_/actions_ 都空闲时读，否则占用总线会打断流式轨迹；
    // 不在 begin() 里死等，避免舵机没插时整机卡住起不来。
    if (!arm_.poseKnown() && !arm_.busy() && !actions_.busy() &&
        (int32_t)(now - next_sync_retry_ms_) >= 0) {
        next_sync_retry_ms_ = now + kLateSyncGapMs;
        if (arm_.syncFromHardware()) {
            notify("boot sync: recovered at %ums", (unsigned)now);
            events_.emitf("arm.synced", "%.1f %.1f %.1f %.1f",
                          arm_.pose().x, arm_.pose().y, arm_.pose().z, arm_.pose().pitch);
        }
    }

    // 顺序有讲究：先让 arm 结算是否到位，动作执行器才知道能不能进下一帧
    arm_.update();

    /* 到位检测必须紧跟 arm_.update()：紧接着的 actions_.update() 可能立刻下发下一帧，
     * 若放在循环末尾，hold_ms=0 的连续帧会让手臂"永远处于运动中"，到位事件就丢了。 */
    reportArmTransition();

    RuleOutput out;
    if (rules_.tick(now, !arm_.busy(), actions_.busy(), &out)) {
        applyRuleOutput(out, now);
    }

    light_.update(now);

    // 手臂空闲时保持当前光照，呼吸灯只由显式 lightmode breath 指令开启。
    actions_.update(now);

    reportActionTransition();
    reportNetTransition();

    if (rules_.mode() != prev_mode_) {
        prev_mode_ = rules_.mode();
        events_.emitf("mode", "%s", modeText(prev_mode_));
    }
}

void LampApp::reportArmTransition() {
    const bool busy = arm_.busy();
    if (prev_arm_busy_ && !busy && arm_.poseKnown()) {
        const WorldPose& p = arm_.pose();
        events_.emitf("arm.arrived", "%.1f %.1f %.1f %.1f", p.x, p.y, p.z, p.pitch);
    }
    prev_arm_busy_ = busy;
}

void LampApp::reportActionTransition() {
    const bool busy = actions_.busy();
    if (busy && actions_.current()) {
        playing_action_ = actions_.current()->name;  // 播完时 cur_ 已清空，先记下来
    }

    const uint32_t done = actions_.doneCount();
    if (done != prev_action_done_) {
        prev_action_done_ = done;
        events_.emitf("arm.done", "%s", playing_action_ ? playing_action_ : "?");
        playing_action_ = nullptr;
    } else if (prev_action_busy_ && !busy) {
        // 没播完就停了：stop / 上位机改目标 / 规则插队。报 fault，不报 arm.done，
        // 否则 Agent 会把"被打断"当成"已完成"，接着下下一步。
        if (playing_action_) {
            events_.emitf("fault", "action %s ABORTED", playing_action_);
            playing_action_ = nullptr;
        }
    }
    prev_action_busy_ = busy;
}

void LampApp::reportNetTransition() {
    const char* s = net_.stateText();
    if (!s || !strcmp(s, prev_net_)) return;
    snprintf(prev_net_, sizeof(prev_net_), "%s", s);
    events_.emitf("net", "%s", s);
}

void LampApp::applyRuleOutput(const RuleOutput& out, uint32_t now) {
    (void)now;
    if (out.light != LightPreset::Keep) light_.preset(out.light);

    if (out.action) {
        if (!actions_.playByName(out.action, millis())) {
            notify("[rule] 动作 %s 播放失败: %s", out.action,
                   actions_.lastError() ? actions_.lastError() : "?");
            events_.emitf("fault", "action %s", out.action);
        }
        // 驼背提醒先闪两下光，比直接抬臂更能吸引余光
        if (!strcmp(out.action, "alert")) {
            light_.flash(2);
            events_.emitf("hunch", "%lu", (unsigned long)rules_.alertCount());
        }
    } else if (out.has_pose) {
        // 视觉跟随：直接走世界坐标，不进动作库（目标是动态的）
        const ArmResult r = arm_.moveWorld(out.pose);
        if (r != ArmResult::Accepted && r != ArmResult::Ok && r != ArmResult::Busy) {
            notify("[rule] 跟随目标不可达 (%s)", resultText(r));
            events_.emitf("fault", "%u %s", (unsigned)r, resultText(r));
        }
    }

    // say 是"让上位机 TTS 播报"，固件自己不出声（没有喇叭，也省得两条链路抢音）
    if (out.say) {
        notify("[say] %s", out.say);
        events_.emitf("say", "%s", out.say);
    }
    if (out.mode_changed) notify("[mode] -> %s", modeText(rules_.mode()));
}

/* ==================== 运动入口 ==================== */

ArmResult LampApp::moveWorld(const WorldPose& target, uint16_t duration_ms) {
    // 上位机直接指定目标时，正在播的桌宠动作必须先让位，否则会吃一个 BUSY
    actions_.stop();
    const ArmResult r = arm_.moveWorld(target, duration_ms);
    if (isFault(r)) events_.emitf("fault", "%u %s", (unsigned)r, resultText(r));
    return r;
}

ArmResult LampApp::moveJoints(const JointAngles& target, uint16_t duration_ms) {
    actions_.stop();
    const ArmResult r = arm_.moveJoints(target, duration_ms);
    if (isFault(r)) events_.emitf("fault", "%u %s", (unsigned)r, resultText(r));
    return r;
}

void LampApp::stop() {
    actions_.stop();
    arm_.stop();
}

/* ==================== 动作与行为 ==================== */

bool LampApp::playAction(const char* name) {
    const bool ok = actions_.playByName(name, millis());
    if (!ok) {
        events_.emitf("fault", "action %s", name ? name : "?");
    }
    return ok;
}

bool LampApp::setMode(Mode mode) {
    rules_.setMode(mode, millis());
    notify("[mode] -> %s", modeText(mode));
    return true;
}

bool LampApp::postEvent(EventType type, float v1, float v2, float v3) {
    RuleOutput out;
    if (!rules_.handle(type, v1, v2, v3, millis(), &out)) return false;
    applyRuleOutput(out, millis());
    return true;
}

/* ==================== 灯光 ==================== */

void LampApp::setLight(uint8_t brightness, uint8_t cct) {
    if (brightness > light_.brightnessMax() || cct > 100) return;
    light_.setTarget(brightness, cct);
    cfg_.light_bri = brightness;
    cfg_.light_cct = cct;
}

/* ==================== 参数 ==================== */

bool LampApp::configureLink4(float cm) {
    if (cm <= 1.0f || cm >= 60.0f) return false;
    cfg_.link4_cm = cm;
    setLink4(cm);  // core 的自由函数：立即影响逆解
    return true;
}

bool LampApp::setTrim(uint8_t axis, float deg) {
    if (axis > 3) return false;
    cfg_.trim_deg[axis] = deg;
    applyConfigToHardware();
    return true;
}

bool LampApp::saveConfig() {
    cfg_.light_bri = light_.targetBrightness();
    cfg_.light_cct = light_.targetColorTemp();
    return store_.save(cfg_);
}

bool LampApp::resetConfig() {
    cfg_ = PersistentConfig{};
    applyConfigToHardware();
    store_.reset();
    return true;
}

}  // namespace learm
