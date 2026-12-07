#include "Kinematics.h"

#include <math.h>

namespace learm {

namespace {
/** 运行时可标定的末端长度，默认取厂家值 */
float g_link4 = kLink4;
}  // namespace

void setLink4(float cm) {
    // 明显异常的标定值直接忽略，避免把可达空间算成负数
    if (cm > 1.0f && cm < 60.0f) g_link4 = cm;
}

float link4() { return g_link4; }

WorldPose forward(const JointAngles& j) {
    const float b = deg2rad(j.base);
    const float s = deg2rad(j.shoulder);
    const float e = deg2rad(j.elbow);
    const float w = deg2rad(j.wrist);
    const float a = s + e + w;  // 末端光轴绝对俯仰
    const float L4 = g_link4;

    // 水平面内的投影半径
    const float r = kLink2 * cosf(s) + kLink3 * cosf(s + e) + L4 * cosf(a);

    WorldPose p;
    p.x = r * cosf(b);
    p.y = r * sinf(b);
    p.z = kLink1 + kLink2 * sinf(s) + kLink3 * sinf(s + e) + L4 * sinf(a);
    p.pitch = rad2deg(a);
    return p;
}

IkResult inverse(const WorldPose& pose) {
    IkResult out;

    if (!isfinite(pose.x) || !isfinite(pose.y) || !isfinite(pose.z) || !isfinite(pose.pitch)) {
        out.status = IkStatus::InvalidInput;
        return out;
    }

    const float alpha = deg2rad(pose.pitch);
    const float radius = sqrtf(pose.x * pose.x + pose.y * pose.y);

    // 底座转角：与 FK 的 x=r*cos(base), y=r*sin(base) 自洽
    out.joints.base = rad2deg(atan2f(pose.y, pose.x));

    // 把腕关节"折回"到肩-肘平面：扣掉末端连杆的贡献
    const float L4 = g_link4;
    const float a = radius - L4 * cosf(alpha);
    const float b = pose.z - kLink1 - L4 * sinf(alpha);

    const float l2sq = kLink2 * kLink2;
    const float l3sq = kLink3 * kLink3;
    const float distSq = a * a + b * b;

    // 余弦定理求肘角
    const float cosElbow = (distSq - l2sq - l3sq) / (2.0f * kLink2 * kLink3);

    if (cosElbow > 1.0f) {
        out.status = IkStatus::OutOfReach;
        return out;
    }
    if (cosElbow < -1.0f) {
        out.status = IkStatus::TooClose;
        return out;
    }

    // 取肘部向下的分支（厂家 ikine 的 sin 取负），因此肘角始终 <= 0
    const float elbow = -acosf(cosElbow);
    const float shoulder =
        atan2f(b, a) - atan2f(kLink3 * sinf(elbow), kLink2 + kLink3 * cosf(elbow));
    const float wrist = alpha - shoulder - elbow;

    out.joints.shoulder = rad2deg(shoulder);
    out.joints.elbow = rad2deg(elbow);
    out.joints.wrist = rad2deg(wrist);
    out.achieved_pitch = pose.pitch;

    IkStatus violated = IkStatus::Ok;
    if (!withinLimits(out.joints, &violated)) {
        out.status = violated;
        return out;
    }

    out.status = IkStatus::Ok;
    return out;
}

IkResult inverseNearestPitch(const WorldPose& pose, float step_deg, float alpha_min,
                             float alpha_max) {
    // 先试精确值，绝大多数情况直接命中
    IkResult exact = inverse(pose);
    if (exact.ok() || exact.status == IkStatus::InvalidInput) {
        return exact;
    }

    if (step_deg <= 0.0f) step_deg = 1.0f;
    if (alpha_min > alpha_max) {
        const float t = alpha_min;
        alpha_min = alpha_max;
        alpha_max = t;
    }

    // 由近及远向两侧扫描，先命中即最近（与厂家"取离请求值更近者"等价）
    for (float d = step_deg; d <= (alpha_max - alpha_min) + 1e-3f; d += step_deg) {
        const float up = pose.pitch + d;
        if (up <= alpha_max) {
            WorldPose try_pose = pose;
            try_pose.pitch = up;
            IkResult r = inverse(try_pose);
            if (r.ok()) return r;
        }

        const float down = pose.pitch - d;
        if (down >= alpha_min) {
            WorldPose try_pose = pose;
            try_pose.pitch = down;
            IkResult r = inverse(try_pose);
            if (r.ok()) return r;
        }

        // 两端都被边界截住，说明区间内已扫完
        if (pose.pitch + d > alpha_max && pose.pitch - d < alpha_min) break;
    }

    // 整段扫描都失败，把最初的失败原因带回去
    return exact;
}

bool withinLimits(const JointAngles& j, IkStatus* violated) {
    auto fail = [&](IkStatus s) {
        if (violated) *violated = s;
        return false;
    };
    if (j.base < kBaseMin || j.base > kBaseMax) return fail(IkStatus::BaseLimit);
    if (j.shoulder < kShoulderMin || j.shoulder > kShoulderMax) return fail(IkStatus::ShoulderLimit);
    if (j.elbow < kElbowMin || j.elbow > kElbowMax) return fail(IkStatus::ElbowLimit);
    if (j.wrist < kWristMin || j.wrist > kWristMax) return fail(IkStatus::WristLimit);
    if (violated) *violated = IkStatus::Ok;
    return true;
}

const char* statusText(IkStatus status) {
    switch (status) {
        case IkStatus::Ok:            return "OK";
        case IkStatus::OutOfReach:    return "OUT_OF_REACH";
        case IkStatus::TooClose:      return "TOO_CLOSE";
        case IkStatus::BaseLimit:     return "BASE_LIMIT";
        case IkStatus::ShoulderLimit: return "SHOULDER_LIMIT";
        case IkStatus::ElbowLimit:    return "ELBOW_LIMIT";
        case IkStatus::WristLimit:    return "WRIST_LIMIT";
        case IkStatus::InvalidInput:  return "INVALID_INPUT";
        default:                      return "UNKNOWN";
    }
}

}  // namespace learm
