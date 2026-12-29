#include "CommandService.h"

#include <ctype.h>
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "../BoardConfig.h"
#include "../core/ActionLibrary.h"
#include "LightValue.h"

namespace learm {

namespace {

const char* stateText(ArmState s) {
    switch (s) {
        case ArmState::Idle:   return "IDLE";
        case ArmState::Moving: return "MOVING";
        case ArmState::Fault:  return "FAULT";
    }
    return "?";
}

/** 轴名 -> 下标，顺序与 JointAngles 一致 */
int axisIndex(const char* name) {
    if (!name) return -1;
    if (!strcmp(name, "base")) return 0;
    if (!strcmp(name, "shoulder")) return 1;
    if (!strcmp(name, "elbow")) return 2;
    if (!strcmp(name, "wrist")) return 3;
    return -1;
}

const char* const kAxisName[4] = {"base", "shoulder", "elbow", "wrist"};

}  // namespace

CommandService::CommandService(LampApp* app, Print* host) : app_(app), host_(host) {}

/* ==================== 二进制帧 ==================== */

void CommandService::reply(uint8_t cmd, const uint8_t* payload, uint8_t len) {
    uint8_t buf[160];
    const uint8_t n = encodeFrame((uint8_t)(cmd | kReplyFlag), payload, len, buf, sizeof(buf));
    if (n > 0 && host_) host_->write(buf, n);
}

void CommandService::replyStatus(uint8_t cmd, ArmResult r) {
    const uint8_t p[2] = {(uint8_t)r, (uint8_t)app_->arm().lastIkStatus()};
    reply(cmd, p, 2);
}

void CommandService::handle(const Frame& f) {
    if (verbose_ && host_) host_->printf("RX cmd=0x%02X len=%u\n", f.cmd, f.len);

    switch (f.cmd) {
        case CMD_VERSION:        onVersion(); break;
        case CMD_MULT_SERVO_MOVE: onMultiServoMove(f); break;
        case CMD_RESET:
            replyStatus(CMD_RESET, app_->arm().home());
            break;
        case CMD_SERVO_READ:     onServoRead(); break;
        case CMD_SET_WORLD_POSE: onSetWorldPose(f); break;
        case CMD_GET_POSE:       onGetPose(); break;
        case CMD_SET_JOINTS:     onSetJoints(f); break;
        case CMD_SET_LIGHT:      onSetLight(f); break;
        case CMD_STOP:
            app_->stop();
            replyStatus(CMD_STOP, ArmResult::Ok);
            break;
        case CMD_SYNC:
            replyStatus(CMD_SYNC, app_->arm().syncFromHardware() ? ArmResult::Ok
                                                                : ArmResult::NotReady);
            break;
        case CMD_ACTION:         onAction(f); break;
        case CMD_ACTION_LIST:    onActionList(); break;
        case CMD_SET_MODE:       onSetMode(f); break;
        case CMD_GET_STATUS:     onGetStatus(); break;
        case CMD_POST_EVENT:     onPostEvent(f); break;
        case CMD_CONFIG:         onConfig(f); break;
        default:
            // 未知命令静默丢弃，避免影响厂家上位机的探测帧
            break;
    }
}

void CommandService::onVersion() {
    const uint8_t p[3] = {CMD_VERSION, SERVO_TYPE_BUS, FW_VERSION_MAJOR};
    reply(CMD_VERSION, p, 3);
}

void CommandService::onMultiServoMove(const Frame& f) {
    const uint8_t count = f.payload[0];
    if (count == 0 || count > 6) {
        replyStatus(CMD_MULT_SERVO_MOVE, ArmResult::InvalidArg);
        return;
    }
    const uint16_t time_ms = readU16(&f.payload[1]);
    for (uint8_t i = 0; i < count; ++i) {
        const uint8_t base = (uint8_t)(3 + i * 3);
        const uint8_t id = f.payload[base];
        const uint16_t pos = readU16(&f.payload[base + 1]);
        if (app_->bus()) app_->bus()->setPosition(id, pos, time_ms);
    }
    replyStatus(CMD_MULT_SERVO_MOVE, ArmResult::Ok);
}

void CommandService::onServoRead() {
    uint8_t p[1 + kServoCount * 3] = {0};
    p[0] = CMD_SERVO_READ;
    for (uint8_t i = 0; i < kServoCount; ++i) {
        const uint8_t id = kServoIds[i];
        const int pos = app_->bus() ? app_->bus()->readPosition(id) : -1;
        const uint16_t v = pos < 0 ? 0xFFFF : (uint16_t)pos;
        p[i * 3 + 1] = id;
        writeU16(&p[i * 3 + 2], v);
    }
    reply(CMD_SERVO_READ, p, (uint8_t)(1 + kServoCount * 3));
}

void CommandService::onSetWorldPose(const Frame& f) {
    if (f.payloadLen() < 10) {
        replyStatus(CMD_SET_WORLD_POSE, ArmResult::InvalidArg);
        return;
    }
    WorldPose target;
    target.x = readI16(&f.payload[0]) * 0.1f;
    target.y = readI16(&f.payload[2]) * 0.1f;
    target.z = readI16(&f.payload[4]) * 0.1f;
    target.pitch = readI16(&f.payload[6]) * 0.1f;
    const uint16_t time_ms = readU16(&f.payload[8]);
    replyStatus(CMD_SET_WORLD_POSE, app_->moveWorld(target, time_ms));
}

void CommandService::onGetPose() {
    uint8_t p[19] = {0};
    p[0] = CMD_GET_POSE;
    p[1] = (uint8_t)app_->arm().state();

    const WorldPose& w = app_->arm().pose();
    writeU16(&p[2], (uint16_t)(int16_t)lroundf(w.x * 10.0f));
    writeU16(&p[4], (uint16_t)(int16_t)lroundf(w.y * 10.0f));
    writeU16(&p[6], (uint16_t)(int16_t)lroundf(w.z * 10.0f));
    writeU16(&p[8], (uint16_t)(int16_t)lroundf(w.pitch * 10.0f));

    const JointAngles& j = app_->arm().joints();
    writeU16(&p[10], (uint16_t)(int16_t)lroundf(j.base * 10.0f));
    writeU16(&p[12], (uint16_t)(int16_t)lroundf(j.shoulder * 10.0f));
    writeU16(&p[14], (uint16_t)(int16_t)lroundf(j.elbow * 10.0f));
    writeU16(&p[16], (uint16_t)(int16_t)lroundf(j.wrist * 10.0f));
    p[18] = (uint8_t)app_->arm().lastIkStatus();

    reply(CMD_GET_POSE, p, 19);
}

void CommandService::onSetJoints(const Frame& f) {
    if (f.payloadLen() < 10) {
        replyStatus(CMD_SET_JOINTS, ArmResult::InvalidArg);
        return;
    }
    JointAngles target;
    target.base = readI16(&f.payload[0]) * 0.1f;
    target.shoulder = readI16(&f.payload[2]) * 0.1f;
    target.elbow = readI16(&f.payload[4]) * 0.1f;
    target.wrist = readI16(&f.payload[6]) * 0.1f;
    const uint16_t time_ms = readU16(&f.payload[8]);
    replyStatus(CMD_SET_JOINTS, app_->moveJoints(target, time_ms));
}

void CommandService::onSetLight(const Frame& f) {
    if (f.payloadLen() != 2 || f.payload[0] > app_->light().brightnessMax() || f.payload[1] > 100) {
        replyStatus(CMD_SET_LIGHT, ArmResult::InvalidArg);
        return;
    }
    app_->setLight(f.payload[0], f.payload[1]);
    replyStatus(CMD_SET_LIGHT, ArmResult::Ok);
}

void CommandService::onAction(const Frame& f) {
    if (f.payloadLen() < 1) {
        replyStatus(CMD_ACTION, ArmResult::InvalidArg);
        return;
    }
    const Action* a = actionAt(f.payload[0]);
    if (!a) {
        replyStatus(CMD_ACTION, ArmResult::InvalidArg);
        return;
    }
    replyStatus(CMD_ACTION, app_->playAction(a->name) ? ArmResult::Accepted
                                                      : ArmResult::Busy);
}

void CommandService::onActionList() {
    // [总数, 总数 × (下标, 名字[9]+NUL)]
    uint8_t p[1 + 12 * 10] = {0};
    const uint8_t total = actionCount();
    p[0] = total;

    uint8_t off = 1;
    for (uint8_t i = 0; i < total; ++i) {
        const Action* a = actionAt(i);
        p[off++] = i;
        strncpy((char*)&p[off], a->name, 9);
        off = (uint8_t)(off + 10);
    }
    reply(CMD_ACTION_LIST, p, off);
}

void CommandService::onSetMode(const Frame& f) {
    if (f.payloadLen() < 1 || f.payload[0] > (uint8_t)Mode::Talk) {
        replyStatus(CMD_SET_MODE, ArmResult::InvalidArg);
        return;
    }
    app_->setMode((Mode)f.payload[0]);
    replyStatus(CMD_SET_MODE, ArmResult::Ok);
}

void CommandService::onGetStatus() {
    uint8_t p[14] = {0};
    p[0] = (uint8_t)app_->arm().state();
    p[1] = (uint8_t)app_->mode();
    p[2] = app_->actions().busy() ? 1 : 0;
    p[3] = app_->light().outputBrightness();
    p[4] = app_->light().targetColorTemp();
    p[5] = app_->arm().poseKnown() ? 1 : 0;
    p[6] = app_->net().online() ? 1 : 0;
    p[7] = app_->net().clientCount();

    const char* ip = app_->net().ip();
    unsigned a = 0, b = 0, c = 0, d = 0;
    if (sscanf(ip, "%u.%u.%u.%u", &a, &b, &c, &d) == 4) {
        p[8] = (uint8_t)a;
        p[9] = (uint8_t)b;
        p[10] = (uint8_t)c;
        p[11] = (uint8_t)d;
    }
    writeU16(&p[12], (uint16_t)app_->rules().alertCount());

    reply(CMD_GET_STATUS, p, 14);
}

void CommandService::onPostEvent(const Frame& f) {
    if (f.payloadLen() < 1 || f.payload[0] > (uint8_t)EventType::VoiceEnd) {
        replyStatus(CMD_POST_EVENT, ArmResult::InvalidArg);
        return;
    }
    float v1 = 0, v2 = 0, v3 = 0;
    if (f.payloadLen() >= 7) {
        v1 = readI16(&f.payload[1]) * 0.1f;
        v2 = readI16(&f.payload[3]) * 0.1f;
        v3 = readI16(&f.payload[5]) * 0.1f;
    }
    const bool acted = app_->postEvent((EventType)f.payload[0], v1, v2, v3);
    replyStatus(CMD_POST_EVENT, acted ? ArmResult::Ok : ArmResult::Busy);
}

void CommandService::onConfig(const Frame& f) {
    if (f.payloadLen() < 1) {
        replyStatus(CMD_CONFIG, ArmResult::InvalidArg);
        return;
    }
    switch (f.payload[0]) {
        case CFG_READ: {
            uint8_t p[13] = {0};
            p[0] = CFG_READ;
            writeU16(&p[1], (uint16_t)(int16_t)lroundf(app_->config().link4_cm * 100.0f));
            for (uint8_t i = 0; i < 4; ++i) {
                writeU16(&p[3 + i * 2], (uint16_t)(int16_t)lroundf(app_->config().trim_deg[i] * 10.0f));
            }
            p[11] = app_->light().targetBrightness();
            p[12] = app_->light().targetColorTemp();
            reply(CMD_CONFIG, p, 13);
            break;
        }
        case CFG_SET_L4: {
            if (f.payloadLen() < 3) {
                replyStatus(CMD_CONFIG, ArmResult::InvalidArg);
                return;
            }
            const float cm = readI16(&f.payload[1]) * 0.01f;
            replyStatus(CMD_CONFIG, app_->configureLink4(cm) ? ArmResult::Ok
                                                             : ArmResult::InvalidArg);
            break;
        }
        case CFG_SET_TRIM: {
            if (f.payloadLen() < 4) {
                replyStatus(CMD_CONFIG, ArmResult::InvalidArg);
                return;
            }
            const uint8_t axis = f.payload[1];
            const float deg = readI16(&f.payload[2]) * 0.1f;
            replyStatus(CMD_CONFIG, app_->setTrim(axis, deg) ? ArmResult::Ok
                                                             : ArmResult::InvalidArg);
            break;
        }
        case CFG_SAVE:
            replyStatus(CMD_CONFIG, app_->saveConfig() ? ArmResult::Ok : ArmResult::NotReady);
            break;
        case CFG_RESET:
            replyStatus(CMD_CONFIG, app_->resetConfig() ? ArmResult::Ok : ArmResult::NotReady);
            break;
        default:
            replyStatus(CMD_CONFIG, ArmResult::InvalidArg);
            break;
    }
}

/* ==================== 文本命令 ==================== */

void CommandService::textLine(const char* fmt, ...) {
    if (!host_) return;
    char buf[160];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    host_->println(buf);
}

void CommandService::textFail(const char* fmt, ...) {
    cmd_failed_ = true;
    if (!host_) return;
    char buf[160];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    host_->println(buf);
}

void CommandService::textPose() {
    const WorldPose& w = app_->arm().pose();
    const JointAngles& j = app_->arm().joints();
    textLine("state=%s  pose=(%.1f, %.1f, %.1f)cm  pitch=%.1f",
             stateText(app_->arm().state()), w.x, w.y, w.z, w.pitch);
    textLine("  base=%.1f  shoulder=%.1f  elbow=%.1f  wrist=%.1f  ik=%s",
             j.base, j.shoulder, j.elbow, j.wrist, statusText(app_->arm().lastIkStatus()));
}

void CommandService::textServos() {
    for (uint8_t i = 0; i < kServoCount; ++i) {
        const uint8_t id = kServoIds[i];
        const int pos = app_->bus() ? app_->bus()->readPosition(id) : -1;
        if (pos < 0) {
            textLine("  servo %u : no-reply", id);
        } else {
            textLine("  servo %u : %4d  (%.1f deg)", id, pos, positionToAngle((uint16_t)pos));
        }
    }
}

void CommandService::textDiag() {
    textLine("---- 自检 ----");
    textLine("state=%s  pose_known=%s  L4=%.2fcm", stateText(app_->arm().state()),
             app_->arm().poseKnown() ? "yes" : "NO (软位姿未经实测校准)", link4());

    int pos[4] = {0};
    for (uint8_t i = 0; i < 4; ++i) {
        pos[i] = app_->bus() ? app_->bus()->readPosition((uint8_t)(6 - i)) : -1;
        if (pos[i] < 0) {
            textLine("舵机 %u 无回包，停止比对（先查供电与总线接线）", 6 - i);
            return;
        }
    }

    const JointMapConfig& m = app_->arm().config().map;
    const float meas[4] = {
        m.base.dir * (positionToAngle((uint16_t)pos[0]) - 90.0f) - m.base.trim_deg,
        m.shoulder.dir * (180.0f - positionToAngle((uint16_t)pos[1])) - m.shoulder.trim_deg,
        m.elbow.dir * (positionToAngle((uint16_t)pos[2]) - 90.0f) - m.elbow.trim_deg,
        m.wrist.dir * (positionToAngle((uint16_t)pos[3]) - 90.0f) - m.wrist.trim_deg,
    };

    const JointAngles& s = app_->arm().joints();
    const float soft[4] = {s.base, s.shoulder, s.elbow, s.wrist};
    const char* name[4] = {"base    ", "shoulder", "elbow   ", "wrist   "};

    textLine("关节        软位姿    实测     偏差");
    for (uint8_t i = 0; i < 4; ++i) {
        textLine("  %s %8.1f %8.1f %8.1f", name[i], soft[i], meas[i], soft[i] - meas[i]);
    }

    const WorldPose w = forward(JointAngles{meas[0], meas[1], meas[2], meas[3]});
    textLine("实测世界位姿 (%.1f, %.1f, %.1f)cm  pitch=%.1f", w.x, w.y, w.z, w.pitch);
}

void CommandService::textStatus() {
    const ActionRunner& ar = app_->actions();
    textLine("---- 状态 ----");
    textLine("arm=%s  pose_known=%s  mode=%s  alert_count=%u",
             stateText(app_->arm().state()), app_->arm().poseKnown() ? "yes" : "no",
             modeText(app_->mode()), app_->rules().alertCount());
    textLine("action=%s  step=%u  busy=%s  plays=%u%s%s", ar.current() ? ar.current()->name : "-",
             ar.current() ? ar.stepIndex() : 0, ar.busy() ? "yes" : "no", ar.playCount(),
             ar.lastError() ? "  err=" : "", ar.lastError() ? ar.lastError() : "");
    textLine("light: out=%u/%u  target=%u/%u  breathing=%s  module=%s  bri_max=%u",
             app_->light().outputBrightness(), app_->light().outputColorTemp(),
             app_->light().targetBrightness(), app_->light().targetColorTemp(),
             app_->light().breathing() ? "on" : "off",
             app_->light().present() ? "present" : "NOT CONNECTED", app_->light().brightnessMax());
    textLine("net: %s", app_->net().stateText());
    textLine("cfg: L4=%.2fcm  trim=(%.1f, %.1f, %.1f, %.1f)  source=%s", app_->config().link4_cm,
             app_->config().trim_deg[0], app_->config().trim_deg[1], app_->config().trim_deg[2],
             app_->config().trim_deg[3], app_->configLoaded() ? "flash" : "default");
}

void CommandService::textActions() {
    textLine("---- 动作表（%u 个）----", actionCount());
    for (uint8_t i = 0; i < actionCount(); ++i) {
        const Action* a = actionAt(i);
        textLine("  %2u  %-8s %s%s", i, a->name, a->label, a->loop ? "  [循环]" : "");
    }
}

void CommandService::textConfig() {
    textLine("cfg: L4=%.2fcm  trim base/shoulder/elbow/wrist = %.1f / %.1f / %.1f / %.1f",
             app_->config().link4_cm, app_->config().trim_deg[0], app_->config().trim_deg[1],
             app_->config().trim_deg[2], app_->config().trim_deg[3]);
    textLine("     灯的默认亮度/色温 = %u / %u    来源=%s", app_->config().light_bri,
             app_->config().light_cct, app_->configLoaded() ? "flash" : "default");
    textLine("     wifi ssid=\"%s\"", app_->config().ssid[0] ? app_->config().ssid : "(未设置，开热点)");
}

void CommandService::printHelp() {
    textLine("---- LampArm 命令（行尾回车，命令字全小写）----");
    textLine(" help                    本帮助");
    textLine(" ver / status            版本+舵机 / 全局状态");
    textLine(" pose X Y Z PITCH [T]    世界坐标运动，cm/度，T 毫秒(省略自动)");
    textLine(" joint B S E W [T]       关节角运动，度");
    textLine(" roll DEG                灯头自转(2 号舵机)，-90..90");
    textLine(" servo [ID POS [T]]      回读全部 / 单舵机直控 0..1000");
    textLine(" scan [起ID] [止ID]      探测总线并打印原始回包");
    textLine(" get / diag / sync       位姿 / 自检 / 回读对齐");
    textLine(" home [T]                回机械零点");
    textLine(" stop                    立即停止");
    textLine(" light BRI CCT           亮度 0..%u，色温 0..100", app_->light().brightnessMax());
    textLine(" lightmode NAME BRI      场景灯效: white/warm/night/breath/rainbow/ocean/warning/sleep");
    textLine("                         亮度 0..%u，0 关灯，breath/rainbow 开启后固定 35/60", app_->light().brightnessMax());
    textLine(" actions                 动作表");
    textLine(" action NAME             播动作：home/nod/shake/look_l/look_r/look_c/");
    textLine("                         alert/greet/sigh/sleep/breathe/near");
    textLine(" mode [NAME]             查/设模式：manual/idle/follow/alert/talk");
    textLine(" event TYPE [X Y Z]      TYPE: object/lost/hunch/posture/voice/voiceend");
    textLine(" cfg                     查看标定参数");
    textLine(" cfg l4 CM               改末端长度（换灯罩后必做）");
    textLine(" cfg trim AXIS DEG       AXIS: base/shoulder/elbow/wrist");
    textLine(" cfg save / cfg reset    存 Flash / 恢复默认");
    textLine(" net                     网络状态");
    textLine(" wifi SSID PASS          连路由（空 SSID 则开热点）");
    textLine("-----------------------------------------------");
    textLine(" 每条命令末尾回一行哨兵：成功 OK <命令>，失败 ERR <命令>");
    textLine(" 固件主动上报：EVT arm.arrived/arm.done/hunch/mode/say/fault/net");
}

void CommandService::handleText(char* line) {
    // 命令名要在 tokenize 之前抄出来：handleTextImpl 里 strtok_r 会就地改写缓冲
    char op[12] = {0};
    uint8_t k = 0;
    const char* p = line;
    while (*p == ' ' || *p == '\t') ++p;
    for (; *p && !isspace((unsigned char)*p) && k < 11; ++p) {
        op[k++] = (char)tolower((unsigned char)*p);
    }
    op[k] = '\0';
    if (k == 0) return;  // 空行不回哨兵，否则每敲一个回车就多一条噪声

    cmd_failed_ = false;
    handleTextImpl(line);

    if (host_) host_->printf(cmd_failed_ ? "ERR %s\n" : "OK %s\n", op);
}

void CommandService::handleTextImpl(char* line) {
    char* tok[8] = {nullptr};
    uint8_t n = 0;
    char* save = nullptr;
    for (char* t = strtok_r(line, " \t\r\n", &save); t && n < 8; t = strtok_r(nullptr, " \t\r\n", &save)) {
        tok[n++] = t;
    }
    if (n == 0) return;

    char op[12] = {0};
    uint8_t k = 0;
    for (; tok[0][k] && k < 11; ++k) op[k] = (char)tolower((unsigned char)tok[0][k]);
    op[k] = '\0';

    auto num = [&](uint8_t idx, float dflt) -> float {
        return idx < n ? (float)atof(tok[idx]) : dflt;
    };
    auto ms_arg = [&](uint8_t idx) -> uint16_t {
        const float v = num(idx, 0.0f);
        return v <= 0.0f ? 0 : (uint16_t)v;
    };

    if (!strcmp(op, "help") || !strcmp(op, "?")) {
        printHelp();
        return;
    }

    if (!strcmp(op, "ver") || !strcmp(op, "version")) {
        textLine("LampArm fw %d.%d.%d  servo=BUS ids=2..6  baud=%d  L4=%.2f", FW_VERSION_MAJOR,
                 FW_VERSION_MINOR, FW_VERSION_PATCH, HOST_SERIAL_BAUD, link4());
        textServos();
        return;
    }

    if (!strcmp(op, "status")) {
        textStatus();
        return;
    }

    if (!strcmp(op, "pose")) {
        if (n < 5) {
            textFail("用法: pose X Y Z PITCH [TIME_MS]");
            return;
        }
        WorldPose t;
        t.x = num(1, 15.0f);
        t.y = num(2, 0.0f);
        t.z = num(3, 15.0f);
        t.pitch = num(4, -30.0f);
        const ArmResult r = app_->moveWorld(t, ms_arg(5));
        if (r != ArmResult::Accepted && r != ArmResult::Ok) cmd_failed_ = true;
        textLine("pose %s  ik=%s", resultText(r), statusText(app_->arm().lastIkStatus()));
        if (r == ArmResult::Accepted || r == ArmResult::Ok) textPose();
        return;
    }

    if (!strcmp(op, "joint") || !strcmp(op, "joints")) {
        if (n < 5) {
            textFail("用法: joint BASE SHOULDER ELBOW WRIST [TIME_MS]");
            return;
        }
        JointAngles t;
        t.base = num(1, 0.0f);
        t.shoulder = num(2, 90.0f);
        t.elbow = num(3, -45.0f);
        t.wrist = num(4, 0.0f);
        const ArmResult r = app_->moveJoints(t, ms_arg(5));
        if (r != ArmResult::Accepted && r != ArmResult::Ok) cmd_failed_ = true;
        textLine("joint %s  ik=%s", resultText(r), statusText(app_->arm().lastIkStatus()));
        if (r == ArmResult::Accepted || r == ArmResult::Ok) textPose();
        return;
    }

    if (!strcmp(op, "roll")) {
        if (n < 2) {
            textFail("用法: roll DEG (-90..90)");
            return;
        }
        const ServoCommand c = rollToServo(num(1, 0.0f), app_->arm().config().map);
        if (app_->bus()) app_->bus()->setPosition(c.id, c.position, ms_arg(2) ? ms_arg(2) : 300);
        textLine("roll %.1f deg -> servo %u pos %u", num(1, 0.0f), c.id, c.position);
        return;
    }

    if (!strcmp(op, "scan")) {
        const uint8_t id0 = n > 1 ? (uint8_t)num(1, 1.0f) : 1;
        const uint8_t id1 = n > 2 ? (uint8_t)num(2, 6.0f) : 6;
        uint8_t buf[16];
        textLine("scan id %u..%u, 每只 40ms x 2 种方向控制", id0, id1);
        for (uint8_t id = id0; id <= id1 && id != 0; ++id) {
            for (uint8_t m = 0; m < 2; ++m) {
                const bool sw = (m == 0);
                const uint8_t len = app_->bus() ? app_->bus()->probe(id, buf, sizeof(buf), 40, sw) : 0;
                if (len == 0) {
                    textLine("  id %u [%s] : 无回包", id, sw ? "EN拉低" : "EN保持");
                } else {
                    char hex[64] = {0};
                    uint8_t p = 0;
                    for (uint8_t i = 0; i < len && p + 4 < sizeof(hex); ++i) {
                        p += (uint8_t)snprintf(hex + p, sizeof(hex) - p, "%02X ", buf[i]);
                    }
                    textLine("  id %u [%s] : %u 字节  %s", id, sw ? "EN拉低" : "EN保持", len, hex);
                }
            }
        }
        return;
    }

    if (!strcmp(op, "servo") || !strcmp(op, "servos")) {
        if (n == 1) {
            textServos();
            return;
        }
        if (n < 3) {
            textFail("用法: servo ID POS [TIME_MS]  或  servo（回读全部）");
            return;
        }
        const uint8_t id = (uint8_t)num(1, 0.0f);
        const float pos = num(2, 500.0f);
        if (id < 2 || id > 6) {
            textFail("舵机 ID 只能是 2..6（1 号夹爪已拆除）");
            return;
        }
        if (pos < 0.0f || pos > 1000.0f) {
            textFail("POS 范围 0..1000");
            return;
        }
        const uint16_t t = ms_arg(3) ? ms_arg(3) : 500;
        if (app_->bus()) app_->bus()->setPosition(id, (uint16_t)pos, t);
        textLine("servo %u -> %u  (%ums)", id, (uint16_t)pos, t);
        return;
    }

    if (!strcmp(op, "get")) {
        textPose();
        return;
    }

    if (!strcmp(op, "diag")) {
        textDiag();
        return;
    }

    if (!strcmp(op, "sync")) {
        const bool ok = app_->arm().syncFromHardware();
        if (ok) {
            textLine("sync OK");
            const WorldPose& p = app_->arm().pose();
            app_->events().emitf("arm.synced", "%.1f %.1f %.1f %.1f",
                                 p.x, p.y, p.z, p.pitch);
            textPose();
        } else {
            textFail("sync FAILED");
        }
        return;
    }

    if (!strcmp(op, "home")) {
        const ArmResult hr = app_->arm().home(ms_arg(1) ? ms_arg(1) : 1500);
        if (hr == ArmResult::Accepted || hr == ArmResult::Ok) {
            textLine("home %s", resultText(hr));
        } else {
            textFail("home %s", resultText(hr));
        }
        return;
    }

    if (!strcmp(op, "light")) {
        uint8_t bri, cct;
        if (n != 3 || !parseLightValue(tok[1], app_->light().brightnessMax(), bri) ||
            !parseLightValue(tok[2], 100, cct)) {
            textFail("用法: light BRI CCT  (亮度 0..%u，色温 0..100，均为整数)", app_->light().brightnessMax());
            return;
        }
        app_->setLight(bri, cct);
        textLine("light bri=%u cct=%u%s", bri, cct,
                 app_->light().present() ? "" : "  (调光模块未接入)");
        return;
    }

    if (!strcmp(op, "lightmode")) {
        static const char* const kScenes[] = {"white", "warm", "night", "breath",
                                              "rainbow", "ocean", "warning", "sleep"};
        if (n != 3) {
            textFail("用法: lightmode MODE BRI  (MODE: white/warm/night/breath/rainbow/ocean/warning/sleep)");
            return;
        }
        int8_t scene = -1;
        for (uint8_t i = 0; i < 8; ++i) {
            if (!strcmp(tok[1], kScenes[i])) {
                scene = (int8_t)i;
                break;
            }
        }
        if (scene < 0) {
            textFail("未知灯效，可选: white/warm/night/breath/rainbow/ocean/warning/sleep");
            return;
        }
        uint8_t bri;
        if (!parseLightValue(tok[2], app_->light().brightnessMax(), bri)) {
            textFail("亮度须为 0..%u 的整数", app_->light().brightnessMax());
            return;
        }
        app_->light().setScene((uint8_t)scene, bri);
        textLine("lightmode %s bri=%u%s", tok[1], app_->light().targetBrightness(),
                 app_->light().present() ? "" : "  (调光模块未接入)");
        return;
    }

    if (!strcmp(op, "stop")) {
        app_->stop();
        textLine("stop OK");
        return;
    }

    if (!strcmp(op, "actions")) {
        textActions();
        return;
    }

    if (!strcmp(op, "action")) {
        if (n < 2) {
            textFail("用法: action NAME（actions 查看全部）");
            return;
        }
        if (!findAction(tok[1])) {
            textFail("没有这个动作: %s", tok[1]);
            return;
        }
        const bool ok = app_->playAction(tok[1]);
        if (ok) textLine("action %s  started", tok[1]);
        else textFail("action %s  FAILED", tok[1]);
        if (!ok && app_->actions().lastError()) textLine("  err=%s", app_->actions().lastError());
        return;
    }

    if (!strcmp(op, "mode")) {
        if (n == 1) {
            textLine("mode=%s", modeText(app_->mode()));
            return;
        }
        Mode m;
        if (!parseMode(tok[1], &m)) {
            textFail("模式只能是 manual/idle/follow/alert/talk");
            return;
        }
        app_->setMode(m);
        textLine("mode -> %s", modeText(m));
        return;
    }

    if (!strcmp(op, "event")) {
        if (n < 2) {
            textFail("用法: event TYPE [X Y Z]");
            textLine("  TYPE: object/lost/hunch/posture/voice/voiceend");
            return;
        }
        EventType type;
        if (!parseEvent(tok[1], &type)) {
            textFail("未知事件: %s", tok[1]);
            return;
        }
        const bool acted = app_->postEvent(type, num(2, 0.0f), num(3, 0.0f), num(4, 0.0f));
        textLine("event %s -> %s", eventText(type), acted ? "acted" : "ignored");
        return;
    }

    if (!strcmp(op, "cfg")) {
        if (n == 1) {
            textConfig();
            return;
        }
        if (!strcmp(tok[1], "l4")) {
            if (n < 3) {
                textFail("用法: cfg l4 CM");
                return;
            }
            const bool ok = app_->configureLink4(num(2, 0.0f));
            textLine("cfg l4 -> %.2fcm %s", link4(), ok ? "OK（记得 cfg save）" : "拒绝（合理范围 1~60）");
            return;
        }
        if (!strcmp(tok[1], "trim")) {
            if (n < 4) {
                textFail("用法: cfg trim base|shoulder|elbow|wrist DEG");
                return;
            }
            const int idx = axisIndex(tok[2]);
            if (idx < 0) {
                textFail("轴名只能是 base/shoulder/elbow/wrist");
                return;
            }
            app_->setTrim((uint8_t)idx, num(3, 0.0f));
            textLine("cfg trim %s = %.1f（记得 cfg save）", kAxisName[idx], num(3, 0.0f));
            return;
        }
        if (!strcmp(tok[1], "save")) {
            if (app_->saveConfig()) textLine("cfg save OK"); else textFail("cfg save FAILED");
            return;
        }
        if (!strcmp(tok[1], "reset")) {
            if (app_->resetConfig()) textLine("cfg reset OK（下次上电生效默认值）");
            else textFail("cfg reset FAILED");
            return;
        }
        textFail("cfg 子命令: l4 / trim / save / reset");
        return;
    }

    if (!strcmp(op, "net")) {
        textLine("net: %s  online=%s  clients=%u", app_->net().stateText(),
                 app_->net().online() ? "yes" : "no", app_->net().clientCount());
        textLine("     wifi SSID PASS 可现场改账号（记得 cfg save）");
        return;
    }

    if (!strcmp(op, "wifi")) {
        if (n < 2) {
            textFail("用法: wifi SSID [PASS]（SSID 传 - 表示断开改开热点）");
            return;
        }
        const bool ap = !strcmp(tok[1], "-");
        const char* ssid = ap ? "" : tok[1];
        const char* pass = n > 2 ? tok[2] : "";
        snprintf(app_->config().ssid, sizeof(app_->config().ssid), "%s", ssid);
        snprintf(app_->config().pass, sizeof(app_->config().pass), "%s", pass);
        if (ap) {
            app_->net().enterAccessPoint();
        } else {
            app_->net().setCredentials(ssid, pass);
        }
        textLine(ap ? "wifi -> 热点模式" : "wifi -> 连接 %s", ap ? "" : ssid);
        return;
    }

    textFail("未知命令: %s（输入 help 查看）", op);
}

}  // namespace learm
