/**
 * @file NetLink.h
 * @brief WiFi + TCP 服务端：给上位机（视觉/语音/大模型所在 PC）留一条指令通道
 *
 * 链路设计上刻意做得"没有它也照跑"：
 *   - 有路由 → STA 模式连路由，PC 按打印出来的 IP 连 8266 端口
 *   - 没路由 / 密码错 / 超时 15s → 自动转 AP 模式（LampArm-XXXX / lamp12345），
 *     PC 直连热点即可。演示现场最怕的就是"路由连不上，整套演示崩掉"
 *   - WiFi 永远不是控制链路的前置条件：串口一直可用
 *
 * 协议与串口完全一致（0x55 0x55 帧 + 文本行），所以上位机换通道不用改解析。
 * 最多同时接 2 个客户端：一个跑视觉、一个跑语音调试，超出部分直接拒绝。
 *
 * 地址发现：网络一起来就注册 mDNS，上位机可以直接连 `lamp.local:8266`，
 * 不用把 DHCP 分配的地址写死在配置里（路由器重启换 IP 是常态）。
 */
#pragma once

#include <Arduino.h>
#include <WiFi.h>

namespace learm {

class NetLink {
   public:
    /** @param ssid 为空则直接进 AP 模式 */
    bool begin(const char* ssid, const char* pass);

    /** 周期调用：维护 WiFi 状态、接受新客户端、清理断开的连接 */
    void poll(uint32_t now);

    /** 从任一客户端读一个字节，没有数据返回 -1 */
    int read();

    /** 广播给所有在线客户端；返回实际写出成功的客户端数 */
    size_t write(const uint8_t* data, size_t len);

    bool online() const { return phase_ == Phase::Sta || phase_ == Phase::Ap; }
    bool hasClient() const { return client_count_ > 0; }
    uint8_t clientCount() const { return client_count_; }
    const char* ip() const { return ip_; }
    uint16_t port() const { return kPort; }

    /** 运行时改账号并重连（串口 wifi 命令 / 上位机下发） */
    bool setCredentials(const char* ssid, const char* pass);

    /** 强制转热点模式（现场没有路由时用） */
    void enterAccessPoint();

    /** 一行状态描述，例如 "sta 192.168.1.23:8266 clients=1" */
    const char* stateText() const { return state_text_; }

    /** 当前 WiFi 是否处于 AP 兜底模式 */
    bool accessPoint() const { return phase_ == Phase::Ap; }

    /** mDNS 是否已注册（`lamp.local` 可解析） */
    bool mdnsReady() const { return mdns_started_; }

   private:
    enum class Phase : uint8_t { Off = 0, Connecting, Sta, Ap };

    static constexpr uint16_t kPort = 8266;
    static constexpr uint8_t kMaxClients = 2;
    static constexpr uint32_t kConnectTimeoutMs = 15000;

    Phase phase_ = Phase::Off;
    WiFiServer server_{kPort};
    WiFiClient clients_[kMaxClients];
    uint8_t client_count_ = 0;
    uint32_t phase_ms_ = 0;
    bool mdns_started_ = false;
    char ip_[16] = "0.0.0.0";
    char state_text_[48] = "off";
    char ssid_[33] = {0};
    char pass_[65] = {0};

    void startStation(uint32_t now);
    void startAccessPoint(uint32_t now);
    void acceptClients();
    void refresh();
    void startMdns();
};

}  // namespace learm
