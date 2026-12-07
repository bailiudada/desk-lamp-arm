/**
 * @file CommandService.h
 * @brief 命令分发：把字节流翻译成 LampApp 的业务调用
 *
 * 支持两种输入，可混用：
 *   1) 二进制帧（0x55 0x55 LEN CMD ...），给上位机/脚本用
 *   2) 纯文本行，给串口监视器手工调试用
 *
 * 本层只做"解析 + 回包"，不含任何业务判断：不复位位姿、不停动作、不切模式，
 * 全部委托给 LampApp。这样换通道（TCP→MQTT）或换协议版本都不用动业务。
 *
 * 命令表：
 *   0x01 版本查询          -> [1, 舵机类型, 主版本]
 *   0x03 多舵机脉宽        -> 厂家兼容直通
 *   0x0C 复位              -> 回机械零点
 *   0x0D 读舵机位置        -> 5×(id, pos u16)
 *   0x20 世界坐标绝对运动   -> 状态 + 逆解状态
 *   0x21 查询位姿          -> 状态 + 位姿 4×i16 + 关节 4×i16 + 逆解
 *   0x22 关节角绝对运动
 *   0x23 灯光设定          -> bri, cct
 *   0x24 立即停止
 *   0x25 回读并同步位姿
 *   0x30 播放动作          -> payload[0] = 动作下标
 *   0x31 动作列表          -> [总数, 总数×(下标, 名字[9]+NUL)]
 *   0x32 设置模式          -> payload[0] = Mode
 *   0x33 查询状态          -> 14 字节汇总
 *   0x34 投递事件          -> [类型, x,y,z 各 i16(0.1)]
 *   0x35 配置              -> [子命令, ...]
 *
 * 应答：命令字 | 0x80，载荷首字节为状态码（见 ArmResult）。
 * 文本命令的应答是纯文本，不发二进制帧。
 */
#pragma once

#include <Arduino.h>

#include "../app/LampApp.h"
#include "FrameCodec.h"

namespace learm {

enum CmdId : uint8_t {
    CMD_VERSION = 0x01,
    CMD_MULT_SERVO_MOVE = 0x03,
    CMD_RESET = 0x0C,
    CMD_SERVO_READ = 0x0D,

    CMD_SET_WORLD_POSE = 0x20,
    CMD_GET_POSE = 0x21,
    CMD_SET_JOINTS = 0x22,
    CMD_SET_LIGHT = 0x23,
    CMD_STOP = 0x24,
    CMD_SYNC = 0x25,

    CMD_ACTION = 0x30,
    CMD_ACTION_LIST = 0x31,
    CMD_SET_MODE = 0x32,
    CMD_GET_STATUS = 0x33,
    CMD_POST_EVENT = 0x34,
    CMD_CONFIG = 0x35,
};

enum CfgSub : uint8_t {
    CFG_READ = 0,
    CFG_SET_L4 = 1,
    CFG_SET_TRIM = 2,
    CFG_SAVE = 3,
    CFG_RESET = 4,
};

constexpr uint8_t kReplyFlag = 0x80;

class CommandService {
   public:
    CommandService(LampApp* app, Print* host);

    void handle(const Frame& frame);

    /**
     * @brief 处理一行文本命令，并在末尾补一行哨兵
     *
     * 哨兵格式：成功 `OK <命令>`，失败 `ERR <命令>`。
     * 为什么必须有：文本应答是多行的（status 就七行），上位机无法判断"收完了没有"，
     * 只能靠静默超时去猜——网络抖动一次就会把半截应答当成完整结果。
     * 二进制帧自带长度，不需要哨兵，所以那条路一行都不变。
     */
    void handleText(char* line);

    void printHelp();

    void setVerbose(bool v) { verbose_ = v; }

   private:
    LampApp* app_;
    Print* host_;
    bool verbose_ = false;
    bool cmd_failed_ = false;  // 本次文本命令是否走了失败分支（决定哨兵是 OK 还是 ERR）

    void reply(uint8_t cmd, const uint8_t* payload, uint8_t len);
    void replyStatus(uint8_t cmd, ArmResult r);
    void textLine(const char* fmt, ...);
    void textFail(const char* fmt, ...);
    void handleTextImpl(char* line);

    void textPose();
    void textServos();
    void textDiag();
    void textStatus();
    void textActions();
    void textConfig();

    void onVersion();
    void onMultiServoMove(const Frame& f);
    void onServoRead();
    void onSetWorldPose(const Frame& f);
    void onGetPose();
    void onSetJoints(const Frame& f);
    void onSetLight(const Frame& f);
    void onAction(const Frame& f);
    void onActionList();
    void onSetMode(const Frame& f);
    void onGetStatus();
    void onPostEvent(const Frame& f);
    void onConfig(const Frame& f);
};

}  // namespace learm
