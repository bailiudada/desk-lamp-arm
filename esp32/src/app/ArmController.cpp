#include "ArmController.h"

#include <Arduino.h>

namespace learm {

const char* resultText(ArmResult r) {
    switch (r) {
        case ArmResult::Ok:             return "OK";
        case ArmResult::Accepted:       return "ACCEPTED";
        case ArmResult::Busy:           return "BUSY";
        case ArmResult::NotReady:       return "NOT_READY";
        case ArmResult::OutOfReach:     return "OUT_OF_REACH";
        case ArmResult::LimitViolation: return "LIMIT_VIOLATION";
        case ArmResult::InvalidArg:     return "INVALID_ARG";
        default:                        return "UNKNOWN";
    }
}

ArmController::ArmController(BusServo* bus) : bus_(bus) {
    for (int i = 0; i < 4; ++i) config_.limits[i] = defaultLimit();
}

ArmController::~ArmController() = default;

void ArmController::begin() {
    state_ = ArmState::Idle;
    motion_.active = false;
    // 软位姿从零点起步；若舵机实际不在此处，调用 syncFromHardware() 校准。
    // 注意此时 pose_known_ 必须保持 false：这个零点是凭空构造的，不代表手臂真在那。
    joints_ = config_.home_pose;
    pose_ = forward(joints_);
    pose_known_ = false;
}

void ArmController::sendJoints(const JointAngles& j, uint16_t time_ms) {
    if (!bus_) return;
    ServoCommand cmds[4];
    jointsToServos(j, config_.map, cmds);
    bus_->setPositions(cmds, 4, time_ms);
}

void ArmController::startMotion(const JointAngles& target, uint16_t duration_ms) {
    motion_.from = joints_;
    motion_.to = target;

    if (duration_ms == 0) {
        motion_.plan = planSegment(joints_, target, config_.limits);
    } else {
        // 显式时长（动作库帧）也保留梯形加减速，不再用 accel_ratio=0 退化成线性。
        motion_.plan = planFixedDuration(joints_, target, config_.limits, duration_ms);
    }

    motion_.start_ms = millis();
    motion_.last_stream_ms = 0;
    motion_.active = true;
    state_ = ArmState::Moving;

    if (!config_.enable_streaming || !motion_.plan.needsStreaming()) {
        // 直发模式：终点 + 时长，由舵机内部线性插值
        sendJoints(target, motion_.plan.duration_ms);
        // 软位姿直接记为终点；update() 到时收尾
        joints_ = target;
        pose_ = forward(joints_);
        // 绝对位置已经下发，此后的软位姿与舵机一致
        pose_known_ = true;
    } else {
        // 流式模式：先发一次当前点，避免舵机用旧时长继续跑
        sendJoints(motion_.from, config_.tick_ms);
    }
}

ArmResult ArmController::moveWorld(const WorldPose& target, uint16_t duration_ms) {
    if (!bus_) return ArmResult::NotReady;
    if (busy()) return ArmResult::Busy;

    // 俯仰角：允许退让时复刻厂家"扫最近可行角"的策略，否则视为硬约束
    const IkResult ik = config_.allow_pitch_relax ? inverseNearestPitch(target) : inverse(target);
    last_ik_status_ = ik.status;

    if (!ik.ok()) {
        switch (ik.status) {
            case IkStatus::InvalidInput: return ArmResult::InvalidArg;
            case IkStatus::OutOfReach:
            case IkStatus::TooClose:     return ArmResult::OutOfReach;
            default:                     return ArmResult::LimitViolation;
        }
    }

    return moveJoints(ik.joints, duration_ms);
}

ArmResult ArmController::moveJoints(const JointAngles& target, uint16_t duration_ms) {
    if (!bus_) return ArmResult::NotReady;
    if (busy()) return ArmResult::Busy;

    IkStatus violated = IkStatus::Ok;
    if (!withinLimits(target, &violated)) {
        last_ik_status_ = violated;
        return ArmResult::LimitViolation;
    }

    // 软位姿不可信时不能因"看起来已在目标"就跳过下发：
    // 断电重启后软位姿是默认零点，实际手臂可能因掉电下垂，跳过等于什么都不做。
    if (pose_known_ && maxJointDelta(joints_, target) < 0.2f) {
        joints_ = target;
        pose_ = forward(joints_);
        return ArmResult::Ok;
    }

    startMotion(target, duration_ms);
    return ArmResult::Accepted;
}

void ArmController::update() {
    if (!motion_.active) {
        if (state_ == ArmState::Moving) state_ = ArmState::Idle;
        return;
    }

    const uint32_t elapsed = millis() - motion_.start_ms;

    if (config_.enable_streaming && motion_.plan.needsStreaming()) {
        /* 下发给一个 tick 一次，走向时长也等于一个 tick。
         *
         * 主循环是 5ms 节拍，若每个节拍都发、且告诉舵机"用 2×tick 走到"，
         * 舵机每 5ms 就被新目标打断，只走了 5/40=1/8 的路程——物理位置永远
         * 落后于软位姿，误差一路累积；等主控到点停发，舵机才把欠账在最后
         * 40ms 里一口气冲完，观感就是"快停住时突然加速"。
         *
         * 改成每 tick_ms 采一个梯形点、让舵机恰好用 tick_ms 走到该点：
         * 物理轨迹紧贴采样曲线，减速段末端增量趋零、速度自然趋零。 */
        if (streamFrameDue(elapsed, motion_.last_stream_ms,
                           config_.tick_ms, motion_.plan.duration_ms)) {
            const float s = sampleProgress(motion_.plan, elapsed);
            const JointAngles step = lerpJoints(motion_.from, motion_.to, s);
            sendJoints(step, config_.tick_ms);
            motion_.last_stream_ms = elapsed;
            joints_ = step;
            pose_ = forward(joints_);
        }
    }

    if (elapsed >= motion_.plan.duration_ms) {
        markArrived();
    }
}

void ArmController::markArrived() {
    joints_ = motion_.to;
    pose_ = forward(joints_);
    motion_.active = false;
    state_ = ArmState::Idle;
    pose_known_ = true;
}

void ArmController::stop() {
    if (!motion_.active) {
        // 静止时也重发一次当前位置，等于"锁死"。
        // 但软位姿不可信时绝不能发：那会把手臂硬拉到一个凭空构造的零点。
        if (pose_known_) sendJoints(joints_, 50);
        return;
    }

    // 直发模式下主控并不知道舵机走到了哪，先回读实测位置再保持
    motion_.active = false;
    state_ = ArmState::Idle;
    if (syncFromHardware()) {
        sendJoints(joints_, 100);
    }
}

ArmResult ArmController::home(uint16_t duration_ms) {
    if (busy()) return ArmResult::Busy;
    return moveJoints(config_.home_pose, duration_ms);
}

float ArmController::progress() const {
    if (!motion_.active) return 1.0f;
    const uint32_t elapsed = millis() - motion_.start_ms;
    if (elapsed >= motion_.plan.duration_ms) return 1.0f;
    return (float)elapsed / (float)motion_.plan.duration_ms;
}

bool ArmController::syncFromHardware() {
    if (!bus_) return false;

    // 全部读成功才更新，避免读到一半失败把软位姿写成半真半假的值
    int16_t pos[4] = {0};
    for (int i = 0; i < 4; ++i) {
        // 舵机编号：底座6 肩5 肘4 腕3
        const uint8_t id = (uint8_t)(6 - i);
        const int p = bus_->readPosition(id);
        if (p < 0) return false;
        pos[i] = (int16_t)p;
    }

    // 位置 -> 角度（与 JointMap 的映射相反）
    const JointMapConfig& m = config_.map;
    JointAngles j;
    j.base = m.base.dir * (positionToAngle((uint16_t)pos[0]) - 90.0f) - m.base.trim_deg;
    j.shoulder = m.shoulder.dir * (180.0f - positionToAngle((uint16_t)pos[1])) - m.shoulder.trim_deg;
    j.elbow = m.elbow.dir * (positionToAngle((uint16_t)pos[2]) - 90.0f) - m.elbow.trim_deg;
    j.wrist = m.wrist.dir * (positionToAngle((uint16_t)pos[3]) - 90.0f) - m.wrist.trim_deg;

    joints_ = j;
    pose_ = forward(joints_);
    motion_.active = false;
    state_ = ArmState::Idle;
    pose_known_ = true;
    return true;
}

}  // namespace learm
