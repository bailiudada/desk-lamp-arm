/**
 * @file ActionRunner.h
 * @brief 动作执行器：把 ActionLibrary 里的关键帧序列跑完
 *
 * 不能用 delay 实现——动作期间串口要能收停止命令、WiFi 要能推状态、
 * 灯光渐变要能继续。所以这里是一个"轮询式"状态机：
 *   IDLE → 下发第 0 帧 → MOVING（等 arm 空闲） → HOLDING（等停留时间） → 下一帧 …
 *
 * 单帧下发失败（逆解不可达 / 超限）时整个动作中止，并把原因留在 lastError()，
 * 不会带着错误的中间位姿继续往下播——那会让手臂在关键时刻乱走。
 */
#pragma once

#include <stdint.h>

#include "../core/ActionLibrary.h"
#include "ArmController.h"
#include "LightController.h"

namespace learm {

class ActionRunner {
   public:
    ActionRunner(ArmController* arm, LightController* light) : arm_(arm), light_(light) {}

    /** 播放动作；返回 false 表示动作不存在或参数非法。正在播的动作会被打断 */
    bool play(const Action* action, uint32_t now);
    bool playByName(const char* name, uint32_t now);

    void stop();

    void update(uint32_t now);

    bool busy() const { return phase_ != Phase::Idle; }
    const Action* current() const { return cur_; }
    uint8_t stepIndex() const { return step_; }
    const char* lastError() const { return error_; }
    uint32_t playCount() const { return play_count_; }

    /**
     * @brief 自然播完的次数（不含被打断）
     *
     * 上层靠这个区分"播完了"和"被 stop/新目标打断"——两者都会让 busy() 变 false，
     * 但只有前者该给上位机报 arm.done。否则 Agent 会把打断当成完成，接着下下一步。
     */
    uint32_t doneCount() const { return done_count_; }

   private:
    enum class Phase : uint8_t { Idle = 0, Moving, Holding };

    ArmController* arm_ = nullptr;
    LightController* light_ = nullptr;

    const Action* cur_ = nullptr;
    uint8_t step_ = 0;
    Phase phase_ = Phase::Idle;
    uint32_t hold_start_ms_ = 0;
    uint32_t play_count_ = 0;
    uint32_t done_count_ = 0;
    const char* error_ = nullptr;

    bool applyStep(uint32_t now);
};

}  // namespace learm
