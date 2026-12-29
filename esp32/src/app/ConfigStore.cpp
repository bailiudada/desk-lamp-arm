#include "ConfigStore.h"
#include "LightValue.h"

#include <Preferences.h>
#include <string.h>

namespace learm {

namespace {
constexpr const char* kNamespace = "lampcfg";
constexpr uint16_t kConfigVersion = 1;
}  // namespace

bool ConfigStore::begin() {
    Preferences prefs;
    available_ = prefs.begin(kNamespace, false);
    prefs.end();
    return available_;
}

bool ConfigStore::load(PersistentConfig& cfg) {
    if (!available_) return false;

    Preferences prefs;
    if (!prefs.begin(kNamespace, true)) {  // 只读
        available_ = false;
        return false;
    }

    const uint16_t ver = prefs.getUShort("ver", 0);
    if (ver == 0) {  // 从没存过
        prefs.end();
        return false;
    }

    cfg.version = ver;
    cfg.link4_cm = prefs.getFloat("l4", kLink4);
    prefs.getBytes("trim", cfg.trim_deg, sizeof(cfg.trim_deg));
    prefs.getBytes("dirs", cfg.dir, sizeof(cfg.dir));
    cfg.light_bri = storedBrightness(prefs.getUChar("lbri", cfg.light_bri));
    cfg.light_cct = prefs.getUChar("lcct", cfg.light_cct);

    String ssid = prefs.getString("ssid", "");
    String pass = prefs.getString("pass", "");
    strncpy(cfg.ssid, ssid.c_str(), sizeof(cfg.ssid) - 1);
    strncpy(cfg.pass, pass.c_str(), sizeof(cfg.pass) - 1);

    prefs.end();
    return true;
}

bool ConfigStore::save(const PersistentConfig& cfg) {
    if (!available_) return false;

    Preferences prefs;
    if (!prefs.begin(kNamespace, false)) return false;

    prefs.putUShort("ver", kConfigVersion);
    prefs.putFloat("l4", cfg.link4_cm);
    prefs.putBytes("trim", cfg.trim_deg, sizeof(cfg.trim_deg));
    prefs.putBytes("dirs", cfg.dir, sizeof(cfg.dir));
    prefs.putUChar("lbri", storedBrightness(cfg.light_bri));
    prefs.putUChar("lcct", cfg.light_cct);
    prefs.putString("ssid", cfg.ssid);
    prefs.putString("pass", cfg.pass);

    prefs.end();
    return true;
}

void ConfigStore::reset() {
    if (!available_) return;
    Preferences prefs;
    if (prefs.begin(kNamespace, false)) {
        prefs.clear();
        prefs.end();
    }
}

}  // namespace learm
