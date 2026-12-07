#include "ActionRunner.h"

namespace learm {

bool ActionRunner::play(const Action* action, uint32_t now) {
    if (!action || action->count == 0) return false;

    cur_ = action;
    step_ = 0;
    phase_ = Phase::Idle;
    error_ = nullptr;
    ++play_count_;

    if (!applyStep(now)) {
        cur_ = nullptr;
        return false;
    }
    return true;
}

bool ActionRunner::playByName(const char* name, uint32_t now) {
    return play(findAction(name), now);
}

bool ActionRunner::applyStep(uint32_t now) {
    if (!cur_ || !arm_) return false;
    const ActionStep& s = cur_->steps[step_];

    // 灯光先切：动作开始的那一刻灯就该变了，等手臂到位再切会显得"反应慢"
    if (light_) light_->preset(s.light);

    const ArmResult r = arm_->moveJoints(s.joints, s.duration_ms);
    if (r == ArmResult::Accepted) {
        phase_ = Phase::Moving;
        return true;
    }
    if (r == ArmResult::Ok) {
        // 已经在目标位（比如连续两帧姿态相同），直接进入停留
        phase_ = Phase::Holding;
        hold_start_ms_ = now;
        return true;
    }

    // Busy 说明还有别的运动在跑；其余是真实错误
    error_ = resultText(r);
    phase_ = Phase::Idle;
    return false;
}

void ActionRunner::update(uint32_t now) {
    if (phase_ == Phase::Idle) return;

    if (phase_ == Phase::Moving) {
        if (arm_ && arm_->busy()) return;
        phase_ = Phase::Holding;
        hold_start_ms_ = now;
    }

    const ActionStep& s = cur_->steps[step_];
    if (now - hold_start_ms_ < s.hold_ms) return;

    // 进下一帧
    if (step_ + 1 >= cur_->count) {
        if (!cur_->loop) {
            phase_ = Phase::Idle;
            cur_ = nullptr;
            ++done_count_;  // 只有整段播完才计；stop() 打断不算
            return;
        }
        step_ = 0;
    } else {
        ++step_;
    }

    if (!applyStep(now)) {
        cur_ = nullptr;
    }
}

void ActionRunner::stop() {
    phase_ = Phase::Idle;
    cur_ = nullptr;
    step_ = 0;
}

}  // namespace learm
