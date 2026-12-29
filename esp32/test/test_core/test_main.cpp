/**
 * @file test_main.cpp
 * @brief 控制核心的单元测试（在电脑上跑，不需要硬件）
 *
 *   pio test -e native
 *
 * 这一层能脱机验证，是刻意设计的：运动学算错，实机上表现为"臂乱撞"，
 * 靠肉眼很难定位；在 PC 上用正逆解互校，几秒钟就能发现问题。
 */
#include <math.h>
#include <string.h>
#include <unity.h>

#include "ActionLibrary.h"
#include "BehaviorRules.h"
#include "JointMap.h"
#include "Kinematics.h"
#include "LightPreset.h"
#include "LightValue.h"
#include "MotionPlanner.h"
#include "app/LightController.h"

using namespace learm;

namespace {

void assertJointsNear(const JointAngles& a, const JointAngles& b, float tol_deg) {
    TEST_ASSERT_FLOAT_WITHIN(tol_deg, a.base, b.base);
    TEST_ASSERT_FLOAT_WITHIN(tol_deg, a.shoulder, b.shoulder);
    TEST_ASSERT_FLOAT_WITHIN(tol_deg, a.elbow, b.elbow);
    TEST_ASSERT_FLOAT_WITHIN(tol_deg, a.wrist, b.wrist);
}

}  // namespace

/* ---------------- 运动学 ---------------- */

void test_fk_ik_roundtrip() {
    const JointAngles cases[] = {
        {0.0f, 45.0f, -45.0f, -30.0f},
        {30.0f, 60.0f, -60.0f, 0.0f},
        {-20.0f, 100.0f, -20.0f, -30.0f},
        {45.0f, 80.0f, -70.0f, 20.0f},
    };

    for (const auto& j : cases) {
        const WorldPose pose = forward(j);
        const IkResult ik = inverse(pose);

        TEST_ASSERT_EQUAL_INT_MESSAGE((int)IkStatus::Ok, (int)ik.status, statusText(ik.status));
        assertJointsNear(j, ik.joints, 0.05f);
        TEST_ASSERT_FLOAT_WITHIN(0.05f, pose.pitch, ik.achieved_pitch);
    }
}

void test_pitch_is_accumulated() {
    // 光轴俯仰 = 肩 + 肘 + 腕，三者代数和必须等于 pitch
    JointAngles j{0.0f, 90.0f, -30.0f, -60.0f};
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.0f, forward(j).pitch);

    j.wrist = -90.0f;
    TEST_ASSERT_FLOAT_WITHIN(0.01f, -30.0f, forward(j).pitch);
}

void test_out_of_reach() {
    WorldPose far_pose;
    far_pose.x = 120.0f;
    far_pose.y = 0.0f;
    far_pose.z = 10.0f;
    far_pose.pitch = -30.0f;

    TEST_ASSERT_EQUAL_INT((int)IkStatus::OutOfReach, (int)inverse(far_pose).status);
}

void test_degenerate_target_rejected() {
    // 贴近底座轴线的目标：几何上"过近"，实际会被关节限位先拦下
    // （cosElbow < -1 需要末端折到肩关节上，工作空间内基本不出现）
    WorldPose near_pose;
    near_pose.x = 1.0f;
    near_pose.y = 0.0f;
    near_pose.z = 3.0f;
    near_pose.pitch = -30.0f;

    const IkStatus s = inverse(near_pose).status;
    TEST_ASSERT_NOT_EQUAL((int)IkStatus::Ok, (int)s);
}

void test_invalid_input() {
    WorldPose bad;
    bad.x = NAN;
    TEST_ASSERT_EQUAL_INT((int)IkStatus::InvalidInput, (int)inverse(bad).status);
}

void test_nearest_pitch_falls_back() {
    // 复刻厂家行为：pitch=-85 精确不可达（OUT_OF_REACH），在 [-90, 0] 内扫描
    // 应退让到最近的可行角（实测约 -59），并把"实际达成的俯仰角"如实报回来。
    WorldPose p;
    p.x = 20.0f;
    p.y = 0.0f;
    p.z = 2.0f;
    p.pitch = -85.0f;

    const IkResult r = inverseNearestPitch(p);
    TEST_ASSERT_EQUAL_INT_MESSAGE((int)IkStatus::Ok, (int)r.status, statusText(r.status));

    // 扫描区间与厂家一致：[-90, 0]
    TEST_ASSERT_TRUE(r.achieved_pitch >= -90.0f - 1e-3f);
    TEST_ASSERT_TRUE(r.achieved_pitch <= 0.0f + 1e-3f);
    // 确实退让了，不是"假装成功"
    TEST_ASSERT_TRUE(fabsf(r.achieved_pitch - p.pitch) > 1e-3f);
    // 报回来的达成角必须与关节角自洽，否则上位机看到的姿态是假的
    TEST_ASSERT_FLOAT_WITHIN(0.5f, forward(r.joints).pitch, r.achieved_pitch);
}

void test_strict_pitch_rejects() {
    // 不允许退让时，不可达的 pitch 必须直接失败，不能悄悄改角度
    WorldPose p;
    p.x = 20.0f;
    p.y = 0.0f;
    p.z = 2.0f;
    p.pitch = -85.0f;
    TEST_ASSERT_NOT_EQUAL((int)IkStatus::Ok, (int)inverse(p).status);
}

/* ---------------- 关节映射 ---------------- */

void test_angle_position_mapping() {
    TEST_ASSERT_EQUAL_UINT16(125, angleToPosition(0.0f));
    TEST_ASSERT_EQUAL_UINT16(500, angleToPosition(90.0f));
    TEST_ASSERT_EQUAL_UINT16(875, angleToPosition(180.0f));

    // 超范围必须钳位，不能回绕（回绕会导致舵机反向猛打）
    TEST_ASSERT_EQUAL_UINT16(125, angleToPosition(-45.0f));
    TEST_ASSERT_EQUAL_UINT16(875, angleToPosition(270.0f));

    TEST_ASSERT_FLOAT_WITHIN(0.1f, 90.0f, positionToAngle(500));
}

void test_jointmap_servo_ids() {
    JointAngles j{0.0f, 90.0f, 0.0f, 0.0f};
    JointMapConfig cfg;
    ServoCommand out[4];
    jointsToServos(j, cfg, out);

    TEST_ASSERT_EQUAL_UINT8(kServoBase, out[0].id);
    TEST_ASSERT_EQUAL_UINT8(kServoShoulder, out[1].id);
    TEST_ASSERT_EQUAL_UINT8(kServoElbow, out[2].id);
    TEST_ASSERT_EQUAL_UINT8(kServoWristPitch, out[3].id);

    // base=0 -> 舵机 90 度 -> 500；shoulder=90 -> 180-90=90 -> 500
    TEST_ASSERT_EQUAL_UINT16(500, out[0].position);
    TEST_ASSERT_EQUAL_UINT16(500, out[1].position);
    TEST_ASSERT_EQUAL_UINT16(500, out[2].position);
}

void test_servo_id_table() {
    // 1 号夹爪已拆除，总线只挂 2..6 五只
    TEST_ASSERT_EQUAL_UINT8(5, kServoCount);
    TEST_ASSERT_EQUAL_UINT8(kServoWristRoll, kServoIds[0]);
    TEST_ASSERT_EQUAL_UINT8(kServoBase, kServoIds[kServoCount - 1]);
    for (uint8_t i = 0; i < kServoCount; ++i) {
        TEST_ASSERT_TRUE(kServoIds[i] >= 2 && kServoIds[i] <= 6);
    }
}

void test_roll_mapping_matches_vendor() {
    // 厂家 roll_set()：roll=0 -> 500，roll=-90 -> 875，roll=+90 -> 125
    JointMapConfig cfg;
    TEST_ASSERT_EQUAL_UINT8(kServoWristRoll, rollToServo(0.0f, cfg).id);
    TEST_ASSERT_EQUAL_UINT16(500, rollToServo(0.0f, cfg).position);
    TEST_ASSERT_EQUAL_UINT16(875, rollToServo(-90.0f, cfg).position);
    TEST_ASSERT_EQUAL_UINT16(125, rollToServo(90.0f, cfg).position);
}

/* ---------------- 轨迹规划 ---------------- */

void test_plan_duration_and_ratio() {
    JointLimit limits[4] = {defaultLimit(), defaultLimit(), defaultLimit(), defaultLimit()};

    JointAngles a{0.0f, 45.0f, -45.0f, -30.0f};
    JointAngles b{30.0f, 75.0f, -60.0f, -15.0f};

    const SegmentPlan plan = planSegment(a, b, limits);
    TEST_ASSERT_TRUE(plan.valid);
    TEST_ASSERT_GREATER_THAN_UINT16(0, plan.duration_ms);
    TEST_ASSERT_TRUE(plan.accel_ratio >= 0.0f);
    TEST_ASSERT_TRUE(plan.accel_ratio <= 0.5f);
}

void test_plan_zero_motion() {
    JointLimit limits[4] = {defaultLimit(), defaultLimit(), defaultLimit(), defaultLimit()};
    JointAngles a{0.0f, 45.0f, -45.0f, -30.0f};

    const SegmentPlan plan = planSegment(a, a, limits);
    TEST_ASSERT_TRUE(plan.valid);
    TEST_ASSERT_FALSE(plan.needsStreaming());
    TEST_ASSERT_EQUAL_FLOAT(1.0f, sampleProgress(plan, plan.duration_ms));
}

void test_progress_monotonic_and_endpoints() {
    JointLimit limits[4] = {defaultLimit(), defaultLimit(), defaultLimit(), defaultLimit()};
    JointAngles a{0.0f, 45.0f, -45.0f, -30.0f};
    JointAngles b{40.0f, 90.0f, -70.0f, 0.0f};

    const SegmentPlan plan = planSegment(a, b, limits, 500);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, sampleProgress(plan, 0));
    TEST_ASSERT_EQUAL_FLOAT(1.0f, sampleProgress(plan, plan.duration_ms));

    float prev = -1.0f;
    for (uint32_t t = 0; t <= plan.duration_ms; t += 10) {
        const float s = sampleProgress(plan, t);
        TEST_ASSERT_TRUE(s >= prev - 1e-4f);
        TEST_ASSERT_TRUE(s >= 0.0f && s <= 1.0f);
        prev = s;
    }
}

void test_stream_frame_throttled_to_tick() {
    // 主循环 5ms 一拍，但流式下发必须攒够一个 tick（20ms），
    // 否则舵机每拍被打断、滞后累积，末端会集中补冲。
    const uint16_t tick = 20;
    const uint16_t total = 600;
    TEST_ASSERT_FALSE(streamFrameDue(5, 0, tick, total));
    TEST_ASSERT_FALSE(streamFrameDue(10, 0, tick, total));
    TEST_ASSERT_FALSE(streamFrameDue(15, 0, tick, total));
    TEST_ASSERT_TRUE(streamFrameDue(20, 0, tick, total));   // 满一个 tick
    TEST_ASSERT_FALSE(streamFrameDue(35, 20, tick, total));  // 15ms，还没满
    TEST_ASSERT_TRUE(streamFrameDue(40, 20, tick, total));   // 再满一个
    // 终点无条件补发最后一帧
    TEST_ASSERT_TRUE(streamFrameDue(total, total - 5, tick, total));
}

void test_lerp_hits_endpoints() {
    JointAngles a{0.0f, 45.0f, -45.0f, -30.0f};
    JointAngles b{30.0f, 75.0f, -60.0f, -15.0f};

    assertJointsNear(a, lerpJoints(a, b, 0.0f), 1e-3f);
    assertJointsNear(b, lerpJoints(a, b, 1.0f), 1e-3f);

    const JointAngles mid = lerpJoints(a, b, 0.5f);
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 15.0f, mid.base);
}

void test_max_joint_delta() {
    JointAngles a{0.0f, 45.0f, -45.0f, -30.0f};
    JointAngles b{10.0f, 45.0f, -70.0f, -30.0f};
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 25.0f, maxJointDelta(a, b));
}

void test_fixed_duration_keeps_smooth_trapezoid() {
    // 动作库每帧都有显式时长，也必须算出非零 accel_ratio 走流式梯形，
    // 否则 ArmController 会退化成舵机内部线性插值，起停很硬。
    JointLimit limits[4] = {defaultLimit(), defaultLimit(), defaultLimit(), defaultLimit()};
    const JointAngles rest{0.0f, 75.0f, -35.0f, 0.0f};
    const JointAngles nod{0.0f, 62.0f, -22.0f, -26.0f};
    const SegmentPlan plan = planFixedDuration(rest, nod, limits, 520);

    TEST_ASSERT_TRUE(plan.valid);
    TEST_ASSERT_EQUAL_UINT16(520, plan.duration_ms);
    TEST_ASSERT_TRUE(plan.accel_ratio > 0.01f);
    TEST_ASSERT_TRUE(plan.needsStreaming());
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.0f, sampleProgress(plan, 0));
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 1.0f, sampleProgress(plan, 520));
    // 前 25% 时间的进度必须明显小于线性（有加速段）
    TEST_ASSERT_TRUE(sampleProgress(plan, 130) < 0.25f);
}

/* ---------------- 末端长度运行时可标定 ---------------- */

void test_link4_runtime_change() {
    setLink4(kLink4);
    // 手臂竖直：z = L1 + L2 + L3 + L4，L4 少 4cm，z 就该少 4cm
    const JointAngles up{0.0f, 90.0f, 0.0f, 0.0f};
    const float z0 = forward(up).z;

    setLink4(kLink4 - 4.0f);
    const float z1 = forward(up).z;

    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 4.0f, z0 - z1);
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, kLink4 - 4.0f, link4());

    setLink4(kLink4);
}

void test_link4_rejects_garbage() {
    setLink4(kLink4);
    setLink4(-5.0f);  // 负长度
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, kLink4, link4());
    setLink4(500.0f);  // 明显不合理
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, kLink4, link4());
}

/* ---------------- 动作库 ---------------- */

void test_actions_all_reachable() {
    // 动作库用关节角描述，就必须保证每一帧都落在软限位内，否则播到一半会被拒
    for (uint8_t i = 0; i < actionCount(); ++i) {
        const Action* a = actionAt(i);
        TEST_ASSERT_NOT_NULL(a);
        TEST_ASSERT_TRUE(a->count > 0);
        TEST_ASSERT_TRUE_MESSAGE(strlen(a->name) <= 9, a->name);  // 协议按 10 字节定长传

        for (uint8_t s = 0; s < a->count; ++s) {
            TEST_ASSERT_TRUE_MESSAGE(withinLimits(a->steps[s].joints), a->name);
            TEST_ASSERT_TRUE_MESSAGE(a->steps[s].duration_ms > 0, a->name);
        }
    }
}

void test_action_names_unique() {
    for (uint8_t i = 0; i < actionCount(); ++i) {
        for (uint8_t j = (uint8_t)(i + 1); j < actionCount(); ++j) {
            TEST_ASSERT_TRUE(strcmp(actionAt(i)->name, actionAt(j)->name) != 0);
        }
    }
}

void test_find_action() {
    const Action* a = findAction("nod");
    TEST_ASSERT_NOT_NULL(a);
    TEST_ASSERT_EQUAL_STRING("nod", a->name);

    TEST_ASSERT_NULL(findAction("no_such_action"));
    TEST_ASSERT_NULL(findAction(""));
    TEST_ASSERT_NULL(findAction(nullptr));

    // 越界下标必须安全返回空
    TEST_ASSERT_NULL(actionAt(actionCount()));
}

/* ---------------- 行为规则 ---------------- */

void test_hunchback_first_alert_immediate() {
    BehaviorRules r;
    r.begin(1000);
    RuleOutput o;

    // 上电后第一次驼背必须立刻提醒，不能被"冷却"吃掉
    TEST_ASSERT_TRUE(r.handle(EventType::Hunchback, 0.8f, 0, 0, 2000, &o));
    TEST_ASSERT_EQUAL_STRING("alert", o.action);
    TEST_ASSERT_TRUE(o.light == LightPreset::Alert);
    TEST_ASSERT_TRUE(o.mode_changed);
    TEST_ASSERT_TRUE(r.mode() == Mode::Alert);
    TEST_ASSERT_EQUAL_UINT32(1, r.alertCount());
}

void test_hunchback_cooldown_suppresses_action() {
    BehaviorRules r;
    r.begin(0);
    RuleOutput o;

    r.handle(EventType::Hunchback, 1.0f, 0, 0, 1000, &o);
    TEST_ASSERT_EQUAL_STRING("alert", o.action);

    // 5 秒内再次驼背：只调光，不再抬臂（否则视觉 30fps 会把手臂刷成抽搐）
    TEST_ASSERT_TRUE(r.handle(EventType::Hunchback, 1.0f, 0, 0, 5000, &o));
    TEST_ASSERT_NULL(o.action);
    TEST_ASSERT_TRUE(o.light == LightPreset::WarmMid);
    TEST_ASSERT_EQUAL_UINT32(1, r.alertCount());

    // 冷却期过去后允许再提醒一次
    TEST_ASSERT_TRUE(r.handle(EventType::Hunchback, 1.0f, 0, 0, 1000 + 60000, &o));
    TEST_ASSERT_EQUAL_STRING("alert", o.action);
    TEST_ASSERT_EQUAL_UINT32(2, r.alertCount());
}

void test_posture_ok_returns_idle() {
    BehaviorRules r;
    r.begin(0);
    RuleOutput o;

    r.handle(EventType::Hunchback, 1.0f, 0, 0, 1000, &o);
    TEST_ASSERT_TRUE(r.mode() == Mode::Alert);

    TEST_ASSERT_TRUE(r.handle(EventType::PostureOk, 0, 0, 0, 4000, &o));
    TEST_ASSERT_TRUE(r.mode() == Mode::Idle);
    TEST_ASSERT_EQUAL_STRING("nod", o.action);

    // 本来就好好的，不该"庆祝"
    TEST_ASSERT_FALSE(r.handle(EventType::PostureOk, 0, 0, 0, 5000, &o));
}

void test_manual_ignores_vision() {
    BehaviorRules r;
    r.begin(0);
    r.setMode(Mode::Manual, 0);
    RuleOutput o;

    TEST_ASSERT_FALSE(r.handle(EventType::Hunchback, 1.0f, 0, 0, 1000, &o));
    TEST_ASSERT_FALSE(r.handle(EventType::ObjectSeen, 20, 0, 0, 1000, &o));
    TEST_ASSERT_TRUE(r.mode() == Mode::Manual);
    TEST_ASSERT_EQUAL_UINT32(0, r.alertCount());
}

void test_follow_emits_pose() {
    BehaviorRules r;
    r.begin(0);
    RuleOutput o;

    // 非 Follow 模式下看到物体不动手
    TEST_ASSERT_FALSE(r.handle(EventType::ObjectSeen, 20, 5, 0, 1000, &o));

    r.setMode(Mode::Follow, 1000);
    TEST_ASSERT_TRUE(r.handle(EventType::ObjectSeen, 20, 5, 0, 2000, &o));
    TEST_ASSERT_TRUE(o.has_pose);
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 20.0f, o.pose.x);
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 5.0f, o.pose.y);
    TEST_ASSERT_TRUE(o.light == LightPreset::Focus);

    TEST_ASSERT_TRUE(r.handle(EventType::ObjectLost, 0, 0, 0, 3000, &o));
    TEST_ASSERT_EQUAL_STRING("look_c", o.action);
}

void test_idle_gestures_off_by_default() {
    BehaviorRules r;
    r.begin(0);
    RuleOutput o;
    // 默认关：即使等到间隔、手臂也空闲，也不下发任何桌宠动作
    TEST_ASSERT_FALSE(r.tick(30000, true, false, &o));
    TEST_ASSERT_NULL(o.action);
    r.setIdleGesturesEnabled(true);
    TEST_ASSERT_TRUE(r.tick(30000, true, false, &o));
    TEST_ASSERT_EQUAL_STRING("breathe", o.action);
}

void test_idle_gesture_needs_arm_free() {
    BehaviorRules r;
    r.begin(0);
    // 桌宠动作默认关闭；这里显式打开来验证原有触发条件仍正确
    TEST_ASSERT_FALSE(r.idleGesturesEnabled());
    r.setIdleGesturesEnabled(true);
    RuleOutput o;

    // 没到间隔，不动作
    TEST_ASSERT_FALSE(r.tick(1000, true, false, &o));

    // 到间隔但手臂在动，不能插队
    TEST_ASSERT_FALSE(r.tick(30000, false, false, &o));

    // 手臂空闲，播第一个桌宠动作（呼吸）
    TEST_ASSERT_TRUE(r.tick(30000, true, false, &o));
    TEST_ASSERT_EQUAL_STRING("breathe", o.action);

    // 动作正在播时也不能插队
    TEST_ASSERT_FALSE(r.tick(60000, true, true, &o));
}

void test_alert_auto_exit() {
    BehaviorRules r;
    r.begin(0);
    RuleOutput o;

    r.handle(EventType::Hunchback, 1.0f, 0, 0, 1000, &o);
    TEST_ASSERT_TRUE(r.mode() == Mode::Alert);

    // 保持期结束自动回落待机，并把灯恢复中性（否则会一直暖着）
    TEST_ASSERT_TRUE(r.tick(1000 + 30001, true, false, &o));
    TEST_ASSERT_TRUE(r.mode() == Mode::Idle);
    TEST_ASSERT_TRUE(o.light == LightPreset::Neutral);
}

/* ---------------- 灯板 ---------------- */

void test_light_command_range() {
    uint8_t value = 0;
    TEST_ASSERT_TRUE(parseLightValue("0", kLampBrightnessMax, value));
    TEST_ASSERT_EQUAL_UINT8(0, value);
    TEST_ASSERT_TRUE(parseLightValue("200", kLampBrightnessMax, value));
    TEST_ASSERT_EQUAL_UINT8(200, value);
    TEST_ASSERT_TRUE(parseLightValue("100", 100, value));
    TEST_ASSERT_FALSE(parseLightValue("101", 100, value));
    const char* bad[] = {nullptr, "", "-1", "201", "255", "256", "99999999999999", "1.5", "1e2", "30x"};
    for (const auto* token : bad) TEST_ASSERT_FALSE(parseLightValue(token, kLampBrightnessMax, value));
    TEST_ASSERT_EQUAL_UINT8(100, value);
}

void test_light_brightness_range_and_presets() {
    NullLightDriver driver;
    LightController light;
    light.begin(&driver, 255, 100);
    TEST_ASSERT_EQUAL_UINT8(200, light.brightnessMax());
    TEST_ASSERT_EQUAL_UINT8(0, driver.brightness());
    for (uint32_t t = 0; t <= 650; t += 5) light.update(t);
    TEST_ASSERT_EQUAL_UINT8(200, driver.brightness());
    for (int i = 200; i >= 0; --i) {
        light.setTarget(i, 100);
        light.update(660 + (200 - i) * 10);
        TEST_ASSERT_EQUAL_UINT8(i, light.targetBrightness());
        TEST_ASSERT_EQUAL_UINT8(i, driver.brightness());
        TEST_ASSERT_EQUAL_UINT8(100, driver.colorTemp());
    }
    light.preset(LightPreset::Focus);
    TEST_ASSERT_EQUAL_UINT8(95, light.targetBrightness());
    TEST_ASSERT_EQUAL_UINT8(80, light.targetColorTemp());
}

void test_light_saved_values_and_invalid_commands() {
    for (int i = 0; i <= 255; ++i) {
        TEST_ASSERT_EQUAL_UINT8(i > 200 ? 200 : i, storedBrightness(i));
    }
    NullLightDriver driver;
    LightController light;
    light.begin(&driver, 201, 45);
    TEST_ASSERT_EQUAL_UINT8(200, light.targetBrightness());
    light.setTarget(99, 1);
    light.setTarget(201, 75);
    light.setTarget(200, 101);
    light.setScene(0, 255);
    light.setScene(3, 201);
    TEST_ASSERT_EQUAL_INT(-1, light.scene());
    TEST_ASSERT_EQUAL_UINT8(99, light.targetBrightness());
    TEST_ASSERT_EQUAL_UINT8(1, light.targetColorTemp());
}

void test_light_scenes_and_off() {
    NullLightDriver driver;
    LightController light;
    light.begin(&driver, 0, 45);
    for (uint8_t mode = 0; mode < 8; ++mode) {
        light.setScene(mode, 200);
        const int expected = mode == 3 ? 35 : mode == 4 ? 60 : 200;
        TEST_ASSERT_EQUAL_UINT8(expected, light.targetBrightness());
        TEST_ASSERT_EQUAL_UINT8(expected, driver.brightness());
        light.setScene(mode, 0);
        TEST_ASSERT_EQUAL_INT(-1, light.scene());
        TEST_ASSERT_EQUAL_UINT8(0, driver.brightness());
        TEST_ASSERT_EQUAL_UINT8(0, light.targetBrightness());
    }
    light.setScene(3, 5);
    light.setTarget(199, 1);
    TEST_ASSERT_EQUAL_UINT8(199, driver.brightness());
    TEST_ASSERT_EQUAL_UINT8(1, driver.colorTemp());
}

/* ---------------- 入口 ---------------- */

void setUp() {}
void tearDown() {}

int main(int, char**) {
    UNITY_BEGIN();

    RUN_TEST(test_fk_ik_roundtrip);
    RUN_TEST(test_pitch_is_accumulated);
    RUN_TEST(test_out_of_reach);
    RUN_TEST(test_degenerate_target_rejected);
    RUN_TEST(test_invalid_input);
    RUN_TEST(test_nearest_pitch_falls_back);
    RUN_TEST(test_strict_pitch_rejects);

    RUN_TEST(test_angle_position_mapping);
    RUN_TEST(test_jointmap_servo_ids);
    RUN_TEST(test_servo_id_table);
    RUN_TEST(test_roll_mapping_matches_vendor);

    RUN_TEST(test_plan_duration_and_ratio);
    RUN_TEST(test_plan_zero_motion);
    RUN_TEST(test_progress_monotonic_and_endpoints);
    RUN_TEST(test_stream_frame_throttled_to_tick);
    RUN_TEST(test_lerp_hits_endpoints);
    RUN_TEST(test_max_joint_delta);
    RUN_TEST(test_fixed_duration_keeps_smooth_trapezoid);

    RUN_TEST(test_link4_runtime_change);
    RUN_TEST(test_link4_rejects_garbage);

    RUN_TEST(test_actions_all_reachable);
    RUN_TEST(test_action_names_unique);
    RUN_TEST(test_find_action);

    RUN_TEST(test_hunchback_first_alert_immediate);
    RUN_TEST(test_hunchback_cooldown_suppresses_action);
    RUN_TEST(test_posture_ok_returns_idle);
    RUN_TEST(test_manual_ignores_vision);
    RUN_TEST(test_follow_emits_pose);
    RUN_TEST(test_idle_gestures_off_by_default);
    RUN_TEST(test_idle_gesture_needs_arm_free);
    RUN_TEST(test_alert_auto_exit);
    RUN_TEST(test_light_command_range);
    RUN_TEST(test_light_brightness_range_and_presets);
    RUN_TEST(test_light_saved_values_and_invalid_commands);
    RUN_TEST(test_light_scenes_and_off);

    return UNITY_END();
}
