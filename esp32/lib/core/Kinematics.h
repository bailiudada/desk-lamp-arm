/**
 * @file Kinematics.h
 * @brief 机械臂台灯 正/逆运动学（纯 C++，不依赖 Arduino，可在 PC 上单元测试）
 *
 * 坐标系约定（与固件控制链路一致）：
 *   - 原点在底座旋转轴与大臂肩关节轴的交点，z 向上
 *   - x 为水平面前方，y 为水平面左方，z 为高度，单位 cm
 *   - base = atan2(y, x)，即 base=0 时灯头指向 +x
 *   - pitch 为灯头光轴相对水平面的俯仰角，向下为负（-90 表示垂直照桌面）
 *
 * 注意：厂家 fkine() 里 L4 项写成了 2*theta3 + theta4，与他自己的 ikine() 不自洽
 *      （ikine 的解是 theta4 = alpha - theta2 - theta3）。本实现按 ikine 的定义统一，
 *      保证 FK(IK(pose)) == pose，可直接用于闭环校验。
 */
#pragma once

#include <stdint.h>

namespace learm {

/* ---------- 连杆参数（cm），与幻尔 LeArm 实测一致 ---------- */
constexpr float kLink1 = 2.89f;   // 底座旋转轴 -> 肩关节
constexpr float kLink2 = 10.43f;  // 肩 -> 肘
constexpr float kLink3 = 8.90f;   // 肘 -> 腕
constexpr float kLink4 = 17.70f;  // 腕 -> 末端出光口（厂家夹爪尖端值）

/**
 * @brief 运行时设置末端长度 L4（腕关节轴心 -> 出光口，cm）
 *
 * 厂家给的 17.70 是"夹爪尖端"到腕轴的距离。末端换成灯罩后，真正的出光口
 * 不在原来的夹爪尖端位置，L4 必须按实物重量：L4 短 2 cm，可达空间就整体缩一圈，
 * 逆解会给出"数学上成立、机械上够不着"的解。所以这一项要能现场标定并存 Flash。
 */
void setLink4(float cm);
float link4();

/* ---------- 关节软限位（度），沿用厂家 ikine 内的判定范围 ---------- */
constexpr float kBaseMin = -90.0f,     kBaseMax = 90.0f;
constexpr float kShoulderMin = 0.0f,   kShoulderMax = 180.0f;
constexpr float kElbowMin = -90.0f,    kElbowMax = 90.0f;
constexpr float kWristMin = -90.0f,    kWristMax = 90.0f;

/* ---------- 数据结构 ---------- */

/** 世界位姿：末端出光口所在位置 + 光轴俯仰角 */
struct WorldPose {
    float x = 15.0f;      // cm
    float y = 0.0f;       // cm
    float z = 15.0f;      // cm
    float pitch = -30.0f; // deg，向下为负
};

/** 四个主动关节角（度），语义顺序固定：底座 / 肩 / 肘 / 腕俯仰 */
struct JointAngles {
    float base = 0.0f;
    float shoulder = 90.0f;
    float elbow = -45.0f;
    float wrist = 0.0f;
};

/** 逆解状态码，带回具体是哪一环失败，便于上位机提示 */
enum class IkStatus : uint8_t {
    Ok = 0,
    OutOfReach,      // 目标超出臂展（余弦定理无解）
    TooClose,        // 目标离底座过近，肘部折叠角超限
    BaseLimit,       // 底座转角超限
    ShoulderLimit,   // 肩关节超限
    ElbowLimit,      // 肘关节超限
    WristLimit,      // 腕关节超限
    InvalidInput,    // NaN / 非法值
};

/** 逆解结果：状态 + 解出的关节角 + 实际达成的俯仰角 */
struct IkResult {
    IkStatus status = IkStatus::InvalidInput;
    JointAngles joints;
    float achieved_pitch = 0.0f;  // 与请求 pitch 不相等时说明是"最近可行姿态"
    bool ok() const { return status == IkStatus::Ok; }
};

/* ---------- 接口 ---------- */

/** 正解：关节角 -> 末端世界位姿（pitch 由三关节角累加得到） */
WorldPose forward(const JointAngles& joints);

/**
 * 逆解：世界位姿 -> 关节角（肘部向下的唯一分支）
 * pitch 视为硬约束，无解直接返回失败状态。
 */
IkResult inverse(const WorldPose& pose);

/**
 * 逆解（带俯仰角退让）：pitch 为偏好值，不可达时向两端搜索最近可行值。
 * 复刻厂家 set_pitch_range() + coordinate_set() 的选解策略：
 *   从请求 pitch 出发，分别向 alpha_min 与 alpha_max 逐度扫描，
 *   取第一个有解的角；两侧都有解时取离请求值更近的那个。
 *   厂家调用 coordinate_set(..., pitch, -90, 0, ...)，即扫描区间固定为 [-90, 0]。
 * 与厂家不同的是：这里把 achieved_pitch 显式报出来，避免"臂动了但光轴指歪了"。
 * @param step_deg  扫描步长，厂家是 1.0
 * @param alpha_min 扫描下界，厂家为 -90
 * @param alpha_max 扫描上界，厂家为 0
 */
IkResult inverseNearestPitch(const WorldPose& pose, float step_deg = 1.0f,
                             float alpha_min = -90.0f, float alpha_max = 0.0f);

/** 关节角是否在软限位内 */
bool withinLimits(const JointAngles& joints, IkStatus* violated = nullptr);

/** 状态码转可读文本 */
const char* statusText(IkStatus status);

/* ---------- 小工具 ---------- */
inline float deg2rad(float d) { return d * 0.017453292519943295f; }
inline float rad2deg(float r) { return r * 57.29577951308232f; }
inline float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }

}  // namespace learm
