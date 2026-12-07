#include "JointMap.h"

namespace learm {
namespace {
constexpr float kPosPerDeg = 750.0f / 180.0f;  // 4.1667
}

uint16_t angleToPosition(float angle_deg) {
    float pos = 125.0f + angle_deg * kPosPerDeg;
    if (pos < (float)kServoPosMin) return kServoPosMin;
    if (pos > (float)kServoPosMax) return kServoPosMax;
    return (uint16_t)(pos + 0.5f);
}

float positionToAngle(uint16_t position) {
    const float pos = (float)(position < kServoPosMin ? kServoPosMin
                                                      : (position > kServoPosMax ? kServoPosMax : position));
    return (pos - 125.0f) / kPosPerDeg;
}

void jointsToServos(const JointAngles& j, const JointMapConfig& cfg, ServoCommand out[4]) {
    // 底座：0 度对应舵机 90 度
    out[0].id = kServoBase;
    out[0].position = angleToPosition(90.0f + cfg.base.dir * (j.base + cfg.base.trim_deg));

    // 肩：理论角 0..180，舵机取补角 180 - shoulder
    out[1].id = kServoShoulder;
    out[1].position =
        angleToPosition(180.0f - cfg.shoulder.dir * (j.shoulder + cfg.shoulder.trim_deg));

    // 肘
    out[2].id = kServoElbow;
    out[2].position = angleToPosition(90.0f + cfg.elbow.dir * (j.elbow + cfg.elbow.trim_deg));

    // 腕俯仰
    out[3].id = kServoWristPitch;
    out[3].position = angleToPosition(90.0f + cfg.wrist.dir * (j.wrist + cfg.wrist.trim_deg));
}

ServoCommand rollToServo(float roll_deg, const JointMapConfig& cfg) {
    const float r = clampf(roll_deg, -90.0f, 90.0f);
    ServoCommand cmd;
    cmd.id = kServoWristRoll;
    cmd.position = angleToPosition(90.0f - cfg.roll.dir * (r + cfg.roll.trim_deg));
    return cmd;
}

}  // namespace learm
