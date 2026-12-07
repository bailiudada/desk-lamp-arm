/**
 * @file JointMap.h
 * @brief 关节角 <-> 总线舵机位置的映射
 *
 * 本机已拆除 1 号夹爪舵机（末端换成补光灯），总线只挂 2..6 五只：
 *   2 腕转 / 3 腕俯仰 / 4 肘 / 5 肩 / 6 底座。
 * 参与补光指向的是 3/4/5/6 四个关节，2 号留作灯头自转（roll）。
 *
 * 统一换算关系（与厂家 theta2servo() 一致）：
 *   舵机角 0..180 度  ->  位置 125..875
 *   position = 125 + angle * (750 / 180)
 */
#pragma once

#include <stdint.h>

#include "Kinematics.h"

namespace learm {

/* ---------- 舵机电气范围 ---------- */
constexpr uint16_t kServoPosMin = 125;
constexpr uint16_t kServoPosMax = 875;
constexpr uint16_t kServoPosMid = 500;

/* ---------- 舵机编号（1 号夹爪已拆除，总线只挂 2..6） ---------- */
constexpr uint8_t kServoWristRoll = 2;
constexpr uint8_t kServoWristPitch = 3;
constexpr uint8_t kServoElbow = 4;
constexpr uint8_t kServoShoulder = 5;
constexpr uint8_t kServoBase = 6;

/** 在线的舵机数量与编号表，顺序即回读顺序 */
constexpr uint8_t kServoCount = 5;
constexpr uint8_t kServoIds[kServoCount] = {kServoWristRoll, kServoWristPitch, kServoElbow,
                                            kServoShoulder, kServoBase};

/** 单条舵机指令 */
struct ServoCommand {
    uint8_t id = 0;
    uint16_t position = kServoPosMid;
};

/**
 * @brief 单个轴的机械校准参数
 *
 * dir  : 方向系数，+1 或 -1。实机装配方向与理论不一致时改这里，不要改运动学。
 * trim : 机械零位补偿（度），用于抵消舵机装配误差，标定后再填。
 */
struct AxisCalib {
    int8_t dir = 1;
    float trim_deg = 0.0f;
};

struct JointMapConfig {
    AxisCalib base{1, 0.0f};
    AxisCalib shoulder{1, 0.0f};
    AxisCalib elbow{1, 0.0f};
    AxisCalib wrist{1, 0.0f};
    AxisCalib roll{1, 0.0f};
};

/** 角度 -> 舵机位置（自动钳位） */
uint16_t angleToPosition(float angle_deg);

/** 舵机位置 -> 角度 */
float positionToAngle(uint16_t position);

/**
 * @brief 四个主动关节角 -> 四条舵机指令
 * @param out 长度必须 >= 4，顺序为 底座/肩/肘/腕俯仰
 */
void jointsToServos(const JointAngles& joints, const JointMapConfig& cfg, ServoCommand out[4]);

/** 腕转（灯头自转）单独一条，roll 范围 [-90, 90] */
ServoCommand rollToServo(float roll_deg, const JointMapConfig& cfg);

}  // namespace learm
