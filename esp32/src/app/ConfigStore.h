/**
 * @file ConfigStore.h
 * @brief 运行参数持久化（ESP32 NVS）
 *
 * 需要跨掉电保存的东西只有几类：
 *   - 末端长度 L4：换灯罩后必须重标，改错就要重烧固件太蠢
 *   - 四个关节的方向与零位补偿：装配方向反了就靠 dir 改，不动运动学
 *   - 灯光的默认亮度/色温：上电应该是用户上次调好的样子
 *   - WiFi 账号：现场没有串口时，靠它连上局域网
 *
 * 不保存的东西：当前位姿、模式、动作进度。这些是瞬时状态，恢复"上次的位姿"
 * 比回到零点更危险——手臂可能已经被人掰动过。
 */
#pragma once

#include <stdint.h>

#include "../core/Kinematics.h"

namespace learm {

struct PersistentConfig {
    uint16_t version = 1;
    float link4_cm = kLink4;
    float trim_deg[4] = {0.0f, 0.0f, 0.0f, 0.0f};  // base / shoulder / elbow / wrist
    int8_t dir[4] = {1, 1, 1, 1};
    uint8_t light_bri = 60;
    uint8_t light_cct = 40;
    char ssid[33] = {0};
    char pass[65] = {0};
};

class ConfigStore {
   public:
    /** 打开 NVS 命名空间；返回是否可用 */
    bool begin();

    /** 读一次；缺失的项保持结构体默认值。返回是否读到过已保存的配置 */
    bool load(PersistentConfig& cfg);

    bool save(const PersistentConfig& cfg);

    /** 清空，下次上电回默认值 */
    void reset();

    bool available() const { return available_; }

   private:
    bool available_ = false;
};

}  // namespace learm
