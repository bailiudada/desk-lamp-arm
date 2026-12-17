#include "MotionPlanner.h"

#include <math.h>

namespace learm {
namespace {

/**
 * 单关节梯形/三角形速度曲线的总时长（秒）
 * 匀加速到 vmax，匀速，再匀减速；距离不够时退化为三角形。
 */
float trapezoidTime(float dist, float vmax, float amax) {
    dist = fabsf(dist);
    if (dist < 1e-4f) return 0.0f;
    if (vmax <= 1e-3f) vmax = 1e-3f;
    if (amax <= 1e-3f) amax = 1e-3f;

    const float t_acc = vmax / amax;
    const float d_acc = 0.5f * amax * t_acc * t_acc;

    if (2.0f * d_acc >= dist) {
        // 三角形：加速到一半距离就减速
        const float t_peak = sqrtf(dist / amax);
        return 2.0f * t_peak;
    }
    return 2.0f * t_acc + (dist - 2.0f * d_acc) / vmax;
}

/** 归一化梯形曲线：加速 a_r*T，匀速，减速 a_r*T，面积恰为 1 */
float normalizedTrapezoid(float t_norm, float a_r) {
    if (a_r <= 1e-4f) {
        return t_norm;  // 退化为线性
    }
    const float vp = 1.0f / (1.0f - a_r);  // 归一化峰值速度

    if (t_norm <= 0.0f) return 0.0f;
    if (t_norm >= 1.0f) return 1.0f;

    if (t_norm < a_r) {
        // 加速段：s = 0.5 * (vp/a_r) * t^2
        return 0.5f * (vp / a_r) * t_norm * t_norm;
    }
    if (t_norm <= 1.0f - a_r) {
        // 匀速段
        return 0.5f * vp * a_r + vp * (t_norm - a_r);
    }
    // 减速段：对称
    const float td = 1.0f - t_norm;
    return 1.0f - 0.5f * (vp / a_r) * td * td;
}

}  // namespace

JointLimit defaultLimit() { return JointLimit{}; }

SegmentPlan planSegment(const JointAngles& from, const JointAngles& to,
                        const JointLimit limits[4], uint16_t min_ms) {
    SegmentPlan plan;

    const float d[4] = {
        fabsf(to.base - from.base),
        fabsf(to.shoulder - from.shoulder),
        fabsf(to.elbow - from.elbow),
        fabsf(to.wrist - from.wrist),
    };

    // 1) 各关节按自己的限值求最短时间，取最大者
    float t_total = 0.0f;
    for (int i = 0; i < 4; ++i) {
        const float ti = trapezoidTime(d[i], limits[i].vmax_deg_s, limits[i].amax_deg_s2);
        if (ti > t_total) t_total = ti;
    }

    if (t_total <= 0.0f) {
        // 不需要运动，给一个最短通信时长即可
        plan.duration_ms = min_ms;
        plan.accel_ratio = 0.0f;
        plan.valid = true;
        return plan;
    }

    float ms = t_total * 1000.0f;
    if (ms < (float)min_ms) ms = (float)min_ms;
    if (ms > 60000.0f) ms = 60000.0f;
    plan.duration_ms = (uint16_t)(ms + 0.5f);

    // 2) 反推加速段占比：保证最吃紧的关节也不超速
    //    峰值归一化速度 = 1 / (1 - a_r)  =>  关节 i 峰值角速度 = d_i / (T * (1 - a_r))
    const float T = (float)plan.duration_ms / 1000.0f;
    float a_r = 0.0f;
    for (int i = 0; i < 4; ++i) {
        if (d[i] < 1e-4f) continue;
        const float needed = 1.0f - d[i] / (T * limits[i].vmax_deg_s);
        if (needed > a_r) a_r = needed;
    }
    // 允许的加速度段占比：0 表示线性，最大不超过 0.5（否则没有匀速段）
    plan.accel_ratio = clampf(a_r, 0.0f, 0.5f);
    plan.valid = true;
    return plan;
}

SegmentPlan planFixedDuration(const JointAngles& from, const JointAngles& to,
                              const JointLimit limits[4], uint16_t duration_ms,
                              float preferred_accel_ratio) {
    SegmentPlan plan;
    if (duration_ms == 0) return planSegment(from, to, limits);

    plan.duration_ms = duration_ms;
    plan.valid = true;

    const float d[4] = {
        fabsf(to.base - from.base),
        fabsf(to.shoulder - from.shoulder),
        fabsf(to.elbow - from.elbow),
        fabsf(to.wrist - from.wrist),
    };
    const float T = (float)duration_ms / 1000.0f;
    float a_r = clampf(preferred_accel_ratio, 0.02f, 0.5f);

    for (int i = 0; i < 4; ++i) {
        if (d[i] < 1e-4f) continue;
        const float vmax = limits[i].vmax_deg_s;
        const float amax = limits[i].amax_deg_s2;

        // 峰值归一化速度 = 1/(1-a_r)，不能超过 vmax
        if (vmax > 1e-3f) {
            const float v_bound = 1.0f - d[i] / (T * vmax);
            if (v_bound < a_r) a_r = v_bound;
        }
        // 峰值归一化加速度 = 1/(a_r*(1-a_r))，不能超过 amax
        if (amax > 1e-3f) {
            const float q = d[i] / (T * T * amax);
            if (q >= 0.25f) {
                a_r = 0.5f;  // 时长太短，只能退化为三角形峰值
            } else {
                const float disc = sqrtf(1.0f - 4.0f * q);
                const float lower = 0.5f * (1.0f - disc);
                const float upper = 0.5f * (1.0f + disc);
                if (a_r < lower) a_r = lower;
                if (a_r > upper) a_r = upper;
            }
        }
    }

    a_r = clampf(a_r, 0.02f, 0.5f);
    plan.accel_ratio = a_r;
    return plan;
}

float sampleProgress(const SegmentPlan& plan, uint32_t t_ms) {
    if (!plan.valid || plan.duration_ms == 0) return 1.0f;
    if (t_ms >= plan.duration_ms) return 1.0f;
    const float t_norm = (float)t_ms / (float)plan.duration_ms;
    return normalizedTrapezoid(t_norm, plan.accel_ratio);
}

bool streamFrameDue(uint32_t elapsed_ms, uint32_t last_ms, uint16_t tick_ms, uint16_t duration_ms) {
    if (tick_ms == 0) return true;  // 防卫：0 退化为每拍都发
    if (elapsed_ms >= duration_ms) return true;  // 终点必须补发最后一帧
    return (elapsed_ms - last_ms) >= tick_ms;
}

JointAngles lerpJoints(const JointAngles& from, const JointAngles& to, float s) {
    JointAngles out;
    out.base = from.base + (to.base - from.base) * s;
    out.shoulder = from.shoulder + (to.shoulder - from.shoulder) * s;
    out.elbow = from.elbow + (to.elbow - from.elbow) * s;
    out.wrist = from.wrist + (to.wrist - from.wrist) * s;
    return out;
}

float maxJointDelta(const JointAngles& from, const JointAngles& to) {
    const float d[4] = {
        fabsf(to.base - from.base),
        fabsf(to.shoulder - from.shoulder),
        fabsf(to.elbow - from.elbow),
        fabsf(to.wrist - from.wrist),
    };
    float m = 0.0f;
    for (float v : d)
        if (v > m) m = v;
    return m;
}

}  // namespace learm
