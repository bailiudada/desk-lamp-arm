/**
 * @file MotionPlanner.h
 * @brief 轨迹规划：由速度/加速度限值算出协调运动时长，并给出归一化插值曲线
 *
 * 核心思想（控制学上最要紧的一点）：
 *   四个关节必须"同时到达"，否则末端走的不是直线而是任意曲线。做法是——
 *   1) 逐关节按梯形速度曲线解出各自所需时间，取最大值作为整段时长 T；
 *   2) 用一条归一化曲线 s(t) ∈ [0,1] 同时驱动所有关节，s 的加速度段占比 a_r
 *      由"最吃紧的那个关节"决定，保证任一关节都不会超过自己的限值。
 *
 * 两种执行模式：
 *   Direct     —— 只把终点和 T 发给舵机，由舵机内部线性插值。总线开销最小，
 *                 但加速度不可控（起停是硬拐点）。
 *   Streaming  —— 由主控按 tick 采样 s(t) 逐点下发。加速度受控、起停平滑，
 *                 代价是总线占用高（每 20ms 一帧 × 4 舵机）。
 *   台灯类应用默认走 Direct 足够；需要"温柔起停"时切 Streaming。
 */
#pragma once

#include <stdint.h>

#include "Kinematics.h"

namespace learm {

/** 单个关节的运动限值 */
struct JointLimit {
    float vmax_deg_s = 180.0f;   // 最大角速度
    float amax_deg_s2 = 600.0f;  // 最大角加速度
};

/** 整段运动的规划结果 */
struct SegmentPlan {
    uint16_t duration_ms = 0;  // 从起点到终点的总时长
    float accel_ratio = 0.0f;  // 加速段占总时长的比例，0 表示纯线性
    bool valid = false;

    /** 是否要求主控逐点下发（存在可控加速度段时需要） */
    bool needsStreaming() const { return valid && accel_ratio > 0.01f; }
};

/** 默认限值：按 LX-16A 带负载估值，偏保守，实机可调 */
JointLimit defaultLimit();

/**
 * @brief 规划一段关节空间运动
 * @param from    起点关节角
 * @param to      终点关节角
 * @param limits  长度 4，顺序 底座/肩/肘/腕
 * @param min_ms  时长下限，避免过短导致舵机跟不上
 */
SegmentPlan planSegment(const JointAngles& from, const JointAngles& to,
                        const JointLimit limits[4], uint16_t min_ms = 120);

/**
 * @brief 按指定总时长规划一段带梯形加减速的运动
 *
 * 预设动作每一帧都写死了时长；之前 ArmController 遇到显式时长会把
 * accel_ratio 清零，退化成舵机内部线性插值，起停很硬。这里在固定总时长下
 * 求一个不超过各关节速度/加速度限值的加速段占比，让动作帧也能走流式梯形曲线。
 */
SegmentPlan planFixedDuration(const JointAngles& from, const JointAngles& to,
                              const JointLimit limits[4], uint16_t duration_ms,
                              float preferred_accel_ratio = 0.35f);

/**
 * @brief 在给定时刻的归一化进度 s ∈ [0,1]
 * @param t_ms 相对本段开始的时间
 */
float sampleProgress(const SegmentPlan& plan, uint32_t t_ms);

/**
 * 流式下发节流：判断本 tick 是否要向舵机发一帧。
 *
 * 主循环 5ms 一拍，但绝不能每拍都发：舵机收到的是"用 T 毫秒走到目标"，
 * 若上一个 T 没走完就被新目标覆盖，物理位置会持续落后于采样曲线，
 * 到终点停发后集中补冲（末端突然加速）。必须攒够一个 tick 再发，
 * 且走向时长与该 tick 相等；到终点时无条件补发一帧确保到达终点。
 *
 * @param elapsed_ms  本段已过去的时间
 * @param last_ms     上次下发时刻（相对本段起点）
 * @param tick_ms     下发周期
 * @param duration_ms 本段总时长
 */
bool streamFrameDue(uint32_t elapsed_ms, uint32_t last_ms, uint16_t tick_ms, uint16_t duration_ms);

/** 按归一化进度插值关节角 */
JointAngles lerpJoints(const JointAngles& from, const JointAngles& to, float s);

/** 四个关节中最大的角位移（度），用于判断"是否需要动" */
float maxJointDelta(const JointAngles& from, const JointAngles& to);

}  // namespace learm
