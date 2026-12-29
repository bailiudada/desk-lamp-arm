#include "NetLink.h"

#include <ESPmDNS.h>
#include <string.h>

namespace learm {

namespace {
constexpr const char* kApPrefix = "LampArm-";
constexpr const char* kApPass = "lamp12345";  // WPA2 最少 8 位
constexpr const char* kMdnsHost = "lamp";     // 上位机连 lamp.local:8266
}  // namespace

bool NetLink::begin(const char* ssid, const char* pass) {
    memset(ssid_, 0, sizeof(ssid_));
    memset(pass_, 0, sizeof(pass_));
    if (ssid) strncpy(ssid_, ssid, sizeof(ssid_) - 1);
    if (pass) strncpy(pass_, pass, sizeof(pass_) - 1);

    WiFi.persistent(false);
    WiFi.setSleep(false);  // 关省电，否则指令延迟会到几百毫秒

    const uint32_t now = millis();
    if (ssid_[0] == '\0') {
        startAccessPoint(now);
    } else {
        startStation(now);
    }
    return true;
}

void NetLink::startStation(uint32_t now) {
    WiFi.mode(WIFI_STA);
    WiFi.begin(ssid_, pass_);
    phase_ = Phase::Connecting;
    phase_ms_ = now;
    snprintf(state_text_, sizeof(state_text_), "connecting %s", ssid_);
}

void NetLink::startAccessPoint(uint32_t now) {
    // SSID 带 MAC 末两字节，同一教室开多台不会重名
    uint8_t mac[6] = {0};
    WiFi.macAddress(mac);
    char ap_ssid[32];
    snprintf(ap_ssid, sizeof(ap_ssid), "%s%02X%02X", kApPrefix, mac[4], mac[5]);

    WiFi.mode(WIFI_AP);
    WiFi.softAP(ap_ssid, kApPass);
    phase_ = Phase::Ap;
    phase_ms_ = now;

    const IPAddress addr = WiFi.softAPIP();
    snprintf(ip_, sizeof(ip_), "%u.%u.%u.%u", addr[0], addr[1], addr[2], addr[3]);
    server_.begin();
    server_.setNoDelay(true);

    snprintf(state_text_, sizeof(state_text_), "ap %s:%u", ip_, kPort);
    Serial.printf("[net] AP \"%s\" pass=\"%s\" %s\n", ap_ssid, kApPass, state_text_);
}

void NetLink::poll(uint32_t now) {
    if (phase_ == Phase::Off) return;

    if (phase_ == Phase::Connecting) {
        if (WiFi.status() == WL_CONNECTED) {
            phase_ = Phase::Sta;
            phase_ms_ = now;
            const IPAddress addr = WiFi.localIP();
            snprintf(ip_, sizeof(ip_), "%u.%u.%u.%u", addr[0], addr[1], addr[2], addr[3]);
            server_.begin();
            server_.setNoDelay(true);
            snprintf(state_text_, sizeof(state_text_), "sta %s:%u", ip_, kPort);
            Serial.printf("[net] STA %s  %s\n", ssid_, state_text_);
        } else if (now - phase_ms_ > kConnectTimeoutMs) {
            // 连不上就别死等：直接开热点，保证现场一定能连上
            Serial.printf("[net] 连接 %s 超时，转 AP 模式\n", ssid_);
            WiFi.disconnect(true);
            startAccessPoint(now);
            return;
        }
    } else if (phase_ == Phase::Sta && WiFi.status() != WL_CONNECTED) {
        // 掉线重连：不断重试，不影响本地控制
        if (now - phase_ms_ > 5000) {
            phase_ms_ = now;
            WiFi.reconnect();
        }
    }

    acceptClients();
    refresh();

    // 网络起来了再注册 mDNS：STA 没拿到 IP 之前 MDNS.begin 会失败且不再重试
    if (!mdns_started_ && (phase_ == Phase::Sta || phase_ == Phase::Ap)) startMdns();
}

void NetLink::startMdns() {
    if (mdns_started_) return;
    if (!MDNS.begin(kMdnsHost)) {
        Serial.println("[net] mDNS 启动失败，用 IP 直连即可");
        return;
    }
    MDNS.addService("lamp", "tcp", kPort);
    MDNS.addServiceTxt("lamp", "tcp", "proto", "text");
    mdns_started_ = true;
    Serial.printf("[net] mDNS %s.local:%u\n", kMdnsHost, kPort);
}

void NetLink::acceptClients() {
    WiFiClient incoming = server_.accept();
    if (!incoming) return;

    if (client_count_ >= kMaxClients) {
        incoming.println("busy: too many clients");
        incoming.stop();
        return;
    }

    incoming.setNoDelay(true);
    incoming.setTimeout(50);
    clients_[client_count_++] = incoming;
    Serial.printf("[net] 客户端接入 %s（在线 %u）\n", incoming.remoteIP().toString().c_str(),
                  client_count_);
}

void NetLink::refresh() {
    uint8_t w = 0;
    for (uint8_t i = 0; i < client_count_; ++i) {
        if (clients_[i] && clients_[i].connected()) {
            // Arduino-ESP32 2.0.17 的 WiFiClient::operator= 先 stop()。
            // 原地赋值会关掉刚接入的连接，只有前面出现空位时才移动。
            if (w != i) {
                clients_[w] = clients_[i];
                clients_[i] = WiFiClient();
            }
            ++w;
        } else {
            clients_[i].stop();
        }
    }
    client_count_ = w;

    if (phase_ == Phase::Sta || phase_ == Phase::Ap) {
        snprintf(state_text_, sizeof(state_text_), "%s %s:%u clients=%u",
                 phase_ == Phase::Ap ? "ap" : "sta", ip_, kPort, client_count_);
    }
}

int NetLink::read() {
    for (uint8_t i = 0; i < client_count_; ++i) {
        if (clients_[i] && clients_[i].available() > 0) return clients_[i].read();
    }
    return -1;
}

size_t NetLink::write(const uint8_t* data, size_t len) {
    size_t sent = 0;
    for (uint8_t i = 0; i < client_count_; ++i) {
        if (!clients_[i] || !clients_[i].connected()) continue;
        // ESP32 core 3.x 的 NetworkClient 没有重写 availableForWrite()，继承 Print
        // 默认返回 0。以前用 availableForWrite() < len 预检会让这里永远跳过，
        // 导致 TCP 能收命令却一个回包都发不出去（OK 哨兵和 EVT 都只走了串口）。
        // 直接 write：内部自带 select 与重试，reply 都很短，不会长时间阻塞。
        if (clients_[i].write(data, len) == len) ++sent;
    }
    return sent;
}

bool NetLink::setCredentials(const char* ssid, const char* pass) {
    if (!ssid || !*ssid) return false;

    for (uint8_t i = 0; i < client_count_; ++i) clients_[i].stop();
    client_count_ = 0;

    // 显式补 NUL：strncpy 在源串正好等长时不会终止，后续 snprintf 会读越界
    memset(ssid_, 0, sizeof(ssid_));
    memset(pass_, 0, sizeof(pass_));
    strncpy(ssid_, ssid, sizeof(ssid_) - 1);
    if (pass) strncpy(pass_, pass, sizeof(pass_) - 1);
    startStation(millis());
    return true;
}

void NetLink::enterAccessPoint() {
    for (uint8_t i = 0; i < client_count_; ++i) clients_[i].stop();
    client_count_ = 0;
    WiFi.disconnect(true);
    delay(100);  // 断开 STA 后立刻开 AP 容易失败，给驱动一点时间
    startAccessPoint(millis());
}

}  // namespace learm
