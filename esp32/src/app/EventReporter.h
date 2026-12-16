/**
 * @file EventReporter.h
 * @brief 主动事件上报：把固件内部发生的事变成一行 `EVT <名字> [参数]`
 *
 * 为什么需要这一层：
 *   命令-应答模型只能回答"你让我做的事做完了吗"，回答不了"你没问但我该告诉你"。
 *   上位机（Agent）必须知道"动作播完了""到位了""模式被规则层改掉了"，否则只能
 *   靠轮询 status 猜——30fps 的视觉循环里每帧都发一条 status，串口和 WiFi 都会堵。
 *
 * 格式（与 docs/02-接口契约.md §2 一致，一行一条，UTF-8）：
 *   EVT arm.arrived <x> <y> <z> <pitch>   一次运动到位
 *   EVT arm.synced <x> <y> <z> <pitch>    位姿从"未知"回读成功（上电自愈或手动 sync）
 *   EVT arm.done <action_name>            一个命名动作整段播完
 *   EVT hunch <count>                     驼背提醒已触发（count = 累计次数）
 *   EVT mode <mode>                       模式切换（含规则层自动切换）
 *   EVT say <text>                        规则层要求上位机 TTS 播报的话（扩展）
 *   EVT fault <code> <text>               动作/运动失败（扩展）
 *   EVT net <state>                       WiFi 状态或客户端数变化（扩展）
 *
 * 三条约束：
 *   1. 事件是"告知"，不是"命令"——上位机不响应也必须继续正常工作。
 *   2. 只在状态真正发生变化时发，不做周期心跳（心跳走 status，别混进来）。
 *   3. 输出走 TeePrint，串口和 TCP 同时看到，调试时两边对得上。
 */
#pragma once

#include <Arduino.h>

namespace learm {

class EventReporter {
   public:
    void setOut(Print* out) { out_ = out; }
    bool ready() const { return out_ != nullptr; }

    /** EVT <name> */
    void emit(const char* name);

    /** EVT <name> <按 fmt 格式化出的参数> */
    void emitf(const char* name, const char* fmt, ...);

    /** 本次上电累计发出多少条事件（诊断用） */
    uint32_t count() const { return count_; }

   private:
    Print* out_ = nullptr;
    uint32_t count_ = 0;

    void write(const char* name, const char* args);
};

}  // namespace learm
