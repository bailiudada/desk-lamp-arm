/**
 * @file ArmController.h
 * @brief 机械臂运动控制：世界坐标 / 关节角 双重入口，带限位校验与轨迹规划
 *
 * 分层关系：
 *   CommandService（协议） -> ArmController（本层） -> JointMap -> BusServo
 *
 * 本层只负责"把目标变成舵机指令"，不含任何业务语义（联动、桌宠行为都放上层）。
 *
 * 位姿状态说明：
 *   内部维护的是"指令位姿"（软位姿），不是实测位姿。总线舵机是开环下发的，
 *   堵转或丢帧都会让实际位置与软位姿产生偏差。需要精确闭环时调用
 *   syncFromHardware() 用 readPosition 回读一次并反解关节角。
 */
#pragma once

#include <stdint.h>

#include "../hal/BusServo.h"
#include "JointMap.h"
#include "Kinematics.h"
#include "MotionPlanner.h"

namespace learm {

enum class ArmState : uint8_t {
    Idle = 0,
    Moving = 1,
    Fault = 2,
};

enum class ArmResult : uint8_t {
    Ok = 0,           // 已到达，无需运动
    Accepted = 1,     // 已受理，开始运动
    Busy = 2,         // 正在运动，拒绝新指令
    NotReady = 3,     // 驱动未初始化
    OutOfReach = 4,   // 逆解不可达
    LimitViolation = 5,
    InvalidArg = 6,
};

const char* resultText(ArmResult r);

/** 控制器配置 */
struct ArmConfig {
    JointMapConfig map;
    JointLimit limits[4];           // 顺序：底座 / 肩 / 肘 / 腕
    JointAngles home_pose;          // 机械零点（标定后填实测值）
    // true = 按 tick 采样下发梯形曲线，起停有加减速、不再像线性那样"咔"一下；
    // 不传时间参数时 planSegment 才会算出 accel_ratio>0 并触发流式。
    bool enable_streaming = true;
    uint16_t tick_ms = 20;          // 流式模式下的下发周期

    /**
     * 俯仰角是否允许退让。
     * 厂家固件是无条件退让的（在 [-90,0] 内扫最近的可行角），因为夹爪姿态差几度无所谓；
     * 但补光灯的光轴方向就是照明方向，退让意味着"照歪了"。
     * true  : 复刻厂家行为，不可达时退让并在应答里回报实际角度
     * false : pitch 视为硬约束，不可达直接拒绝
     */
    bool allow_pitch_relax = true;
};

class ArmController {
   public:
    explicit ArmController(BusServo* bus);
    ~ArmController();

    void begin();

    /** 周期性调用，处理流式下发与运动结束判定 */
    void update();

    /* ---------- 运动入口 ---------- */

    /** 世界坐标绝对运动（cm / 度）。duration_ms 传 0 表示按限值自动规划 */
    ArmResult moveWorld(const WorldPose& target, uint16_t duration_ms = 0);

    /** 关节角绝对运动（度）。duration_ms 传 0 自动规划 */
    ArmResult moveJoints(const JointAngles& target, uint16_t duration_ms = 0);

    /** 立即停止（下发当前位置保持） */
    void stop();

    /** 回到机械零点 */
    ArmResult home(uint16_t duration_ms = 1500);

    /* ---------- 状态查询 ---------- */

    ArmState state() const { return state_; }
    bool busy() const { return state_ == ArmState::Moving; }
    const JointAngles& joints() const { return joints_; }
    const WorldPose& pose() const { return pose_; }
    IkStatus lastIkStatus() const { return last_ik_status_; }
    float progress() const;

    /**
     * @brief 软位姿是否可信
     *
     * 上电时软位姿是凭空构造的默认值，与舵机实际位置无关。此时若拿它和目标比对，
     * 会得出"已经在目标位、不用动"的错误结论——断电重启后手臂因掉电重力下垂、
     * 软位姿却还停在零点，回零命令就会变成空操作。
     * 只有成功 syncFromHardware() 过、或已经下发过一次绝对位置之后才置 true。
     */
    bool poseKnown() const { return pose_known_; }

    /* ---------- 配置 ---------- */

    ArmConfig& config() { return config_; }
    const ArmConfig& config() const { return config_; }

    /** 用实测舵机位置刷新软位姿（阻塞，约 6×30ms） */
    bool syncFromHardware();

   private:
    struct Motion {
        JointAngles from;
        JointAngles to;
        SegmentPlan plan;
        uint32_t start_ms = 0;
        uint32_t last_stream_ms = 0;  // 上次流式下发时刻，用于按 tick 节流
        bool active = false;
    };

    BusServo* bus_ = nullptr;
    ArmConfig config_;
    ArmState state_ = ArmState::Idle;
    JointAngles joints_;
    WorldPose pose_;
    Motion motion_;
    IkStatus last_ik_status_ = IkStatus::Ok;
    bool pose_known_ = false;  // 软位姿是否与实际舵机位置对齐过

    void startMotion(const JointAngles& target, uint16_t duration_ms);
    void sendJoints(const JointAngles& joints, uint16_t time_ms);
    void markArrived();
};

}  // namespace learm
