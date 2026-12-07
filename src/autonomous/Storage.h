#ifndef ARDUROOMBA_AUTONOMOUS_STORAGE_H
#define ARDUROOMBA_AUTONOMOUS_STORAGE_H

#include <Arduino.h>
#include <EEPROM.h>
#include <bearssl/bearssl_hash.h>
#include "../ArduRoombaTypes.h"
#include "Config.h"

namespace ArduRoombaAuto {

/**
 * @file Storage.h
 * @brief Persistent configuration (EEPROM/flash) and wake-up state (RTC memory)
 */

// ---------------------------------------------------------------------------
// Flash configuration (survives power loss; written only when it changes)
// ---------------------------------------------------------------------------
struct StoredConfig {
    uint32_t magic;
    uint16_t layout;

    // Network configuration (erased by a reset)
    char     wifiSsid[33];
    char     wifiPass[65];
    char     serverHost[64];
    uint16_t serverPort;
    uint8_t  serverTls;

    // Admin password (salted SHA-256), kept across resets
    uint8_t  adminSalt[16];
    uint8_t  adminHash[32];
    uint8_t  hasAdmin;

    // Name of this robot, sent to the server as its identity (kept across resets).
    // Empty = the chip id is used. Allowed characters: see validDeviceName().
    char     deviceName[33];

    // Last valid configuration received from the server ("memory" of the ESP)
    uint32_t cfgVersion;
    uint8_t  hasSchedule;
    uint8_t  schedDays;          // bit0 = Sunday ... bit6 = Saturday
    uint8_t  schedHour[7];
    uint8_t  schedMinute[7];

    uint32_t crc;
};

class Storage {
public:
    /// Loads the configuration; falls back to an empty one if invalid.
    void load();
    /// Writes to flash only if something changed. Returns true on success.
    bool save();

    StoredConfig cfg;

    bool hasNetworkConfig() const;
    bool hasAdminPassword() const { return cfg.hasAdmin != 0; }

    void setNetwork(const String& ssid, const String& pass, const String& host,
                    uint16_t port, bool tls);
    void setDeviceName(const String& name) { strlcpy(cfg.deviceName, name.c_str(), sizeof(cfg.deviceName)); }

    /// Name of the setup hotspot: "<robot name>-setup" (or CONFIG_AP_SSID if defined).
    String apSsid() const {
#ifdef CONFIG_AP_SSID
        return String(CONFIG_AP_SSID);
#else
        String s = cfg.deviceName[0] ? String(cfg.deviceName) : String(ADMIN_HOSTNAME);
        if (s.length() > 26) s = s.substring(0, 26);  // an SSID holds 32 characters
        return s + "-setup";
#endif
    }

    /// mDNS / DHCP host name: "roomba", or "roomba-<name>" so that several robots
    /// can live on the same network (characters other than a-z, 0-9 become '-').
    String hostname() const {
        String h = ADMIN_HOSTNAME;
        if (cfg.deviceName[0] != 0) {
            h += '-';
            for (const char* p = cfg.deviceName; *p; p++) {
                char c = *p;
                if (c >= 'A' && c <= 'Z') c = c - 'A' + 'a';
                if (!((c >= 'a' && c <= 'z') || (c >= '0' && c <= '9'))) c = '-';
                h += c;
            }
        }
        return h;
    }
    void setAdminPassword(const String& password);
    bool checkAdminPassword(const String& password) const;

    /// Erases Wi-Fi + server settings (admin password is kept).
    void wipeNetwork();

    /// Fills `out` from the stored last-known schedule.
    void getSchedule(ArduRoomba::ScheduleData& out) const;
    void setSchedule(const ArduRoomba::ScheduleData& in, uint32_t version);

private:
    void setDefaults();
    static uint32_t computeCrc(const StoredConfig& c);
    static void hashPassword(const uint8_t* salt, const String& password, uint8_t* out32);
};

// ---------------------------------------------------------------------------
// RTC memory state (survives deep sleep, lost on power loss)
// ---------------------------------------------------------------------------
enum SyncStatus : int16_t {
    SYNC_NONE        = 0,
    SYNC_OK          = 1,
    SYNC_WIFI_FAIL   = -1,
    SYNC_HTTP_FAIL   = -2,
    SYNC_JSON_FAIL   = -3,
    SYNC_NO_CONFIG   = -4
};

struct RtcState {
    uint32_t magic;
    uint32_t wakeCount;
    uint32_t lastVersion;       // last server config version applied to the Roomba
    int16_t  lastStatus;        // SyncStatus
    int16_t  lastHttpCode;
    uint8_t  failCount;         // consecutive failed syncs
    uint8_t  wakesSinceRoomba;  // wake-ups since the Roomba was last programmed
    uint8_t  channel;
    uint8_t  bssid[6];
    uint8_t  roombaOk;          // last Roomba programming succeeded
    uint8_t  justConfigured;    // set when the setup page was saved: the first sync attempt
                                // that follows reopens the setup hotspot at once if it fails
    uint8_t  pad;               // explicit padding so the CRC covers no hidden bytes
    uint32_t crc;
};

class RtcStore {
public:
    RtcState s;
    /// Returns true if valid state was restored (false = cold boot / power loss).
    bool load();
    void save();
private:
    static uint32_t computeCrc(const RtcState& r);
};

static const uint32_t CFG_MAGIC    = 0x52424F54;  // "RBOT"
static const uint16_t CFG_LAYOUT   = 2;  // 2: added deviceName (an older layout is discarded)
static const uint32_t RTC_MAGIC    = 0x52544331;  // "RTC1"
static const uint32_t RTC_OFFSET   = 32;          // words; first 32 are reserved for eboot

static inline uint32_t crc32(const uint8_t* data, size_t len) {
    uint32_t crc = 0xFFFFFFFFu;
    for (size_t i = 0; i < len; i++) {
        crc ^= data[i];
        for (uint8_t b = 0; b < 8; b++) {
            crc = (crc >> 1) ^ (0xEDB88320u & (0u - (crc & 1u)));
        }
    }
    return ~crc;
}

// ---------------------------------------------------------------------------
// Flash configuration
// ---------------------------------------------------------------------------

inline uint32_t Storage::computeCrc(const StoredConfig& c) {
    return crc32(reinterpret_cast<const uint8_t*>(&c), offsetof(StoredConfig, crc));
}

inline void Storage::setDefaults() {
    memset(&cfg, 0, sizeof(cfg));
    cfg.magic = CFG_MAGIC;
    cfg.layout = CFG_LAYOUT;
    cfg.serverPort = 443;
    cfg.serverTls = 1;
    strlcpy(cfg.deviceName, DEVICE_NAME, sizeof(cfg.deviceName));  // initial name, editable later
}

inline void Storage::load() {
    EEPROM.begin(sizeof(StoredConfig));
    StoredConfig tmp;
    EEPROM.get(0, tmp);
    if (tmp.magic == CFG_MAGIC && tmp.layout == CFG_LAYOUT && tmp.crc == computeCrc(tmp)) {
        cfg = tmp;
        // Make sure strings are terminated even if flash was corrupted in a CRC-valid way.
        cfg.wifiSsid[sizeof(cfg.wifiSsid) - 1] = 0;
        cfg.wifiPass[sizeof(cfg.wifiPass) - 1] = 0;
        cfg.serverHost[sizeof(cfg.serverHost) - 1] = 0;
        cfg.deviceName[sizeof(cfg.deviceName) - 1] = 0;
    } else {
        setDefaults();
    }
}

inline bool Storage::save() {
    cfg.magic = CFG_MAGIC;
    cfg.layout = CFG_LAYOUT;
    cfg.crc = computeCrc(cfg);

    StoredConfig current;
    EEPROM.get(0, current);
    if (memcmp(&current, &cfg, sizeof(cfg)) == 0) {
        return true;  // nothing changed: spare the flash
    }
    EEPROM.put(0, cfg);
    return EEPROM.commit();
}

inline bool Storage::hasNetworkConfig() const {
    return cfg.wifiSsid[0] != 0 && cfg.serverHost[0] != 0 && cfg.serverPort != 0;
}

inline void Storage::setNetwork(const String& ssid, const String& pass, const String& host,
                         uint16_t port, bool tls) {
    strlcpy(cfg.wifiSsid, ssid.c_str(), sizeof(cfg.wifiSsid));
    strlcpy(cfg.wifiPass, pass.c_str(), sizeof(cfg.wifiPass));
    strlcpy(cfg.serverHost, host.c_str(), sizeof(cfg.serverHost));
    cfg.serverPort = port;
    cfg.serverTls = tls ? 1 : 0;
}

inline void Storage::wipeNetwork() {
    memset(cfg.wifiSsid, 0, sizeof(cfg.wifiSsid));
    memset(cfg.wifiPass, 0, sizeof(cfg.wifiPass));
    memset(cfg.serverHost, 0, sizeof(cfg.serverHost));
    cfg.serverPort = 443;
    cfg.serverTls = 1;
    cfg.cfgVersion = 0;
}

inline void Storage::hashPassword(const uint8_t* salt, const String& password, uint8_t* out32) {
    br_sha256_context ctx;
    br_sha256_init(&ctx);
    br_sha256_update(&ctx, salt, 16);
    br_sha256_update(&ctx, password.c_str(), password.length());
    br_sha256_out(&ctx, out32);
    // Light key stretching
    for (uint16_t i = 0; i < 1000; i++) {
        br_sha256_init(&ctx);
        br_sha256_update(&ctx, out32, 32);
        br_sha256_update(&ctx, password.c_str(), password.length());
        br_sha256_out(&ctx, out32);
    }
}

inline void Storage::setAdminPassword(const String& password) {
    for (uint8_t i = 0; i < 16; i += 4) {
        uint32_t r = ESP.random();
        memcpy(cfg.adminSalt + i, &r, 4);
    }
    hashPassword(cfg.adminSalt, password, cfg.adminHash);
    cfg.hasAdmin = 1;
}

inline bool Storage::checkAdminPassword(const String& password) const {
    if (!cfg.hasAdmin) {
        return false;
    }
    uint8_t h[32];
    hashPassword(cfg.adminSalt, password, h);
    uint8_t diff = 0;  // constant-time comparison
    for (uint8_t i = 0; i < 32; i++) {
        diff |= h[i] ^ cfg.adminHash[i];
    }
    return diff == 0;
}

inline void Storage::getSchedule(ArduRoomba::ScheduleData& out) const {
    out = ArduRoomba::ScheduleData();
    out.enabledDays = cfg.schedDays & 0x7F;
    for (uint8_t d = 0; d < 7; d++) {
        out.setDayTime(d, cfg.schedHour[d] % 24, cfg.schedMinute[d] % 60);
    }
}

inline void Storage::setSchedule(const ArduRoomba::ScheduleData& in, uint32_t version) {
    uint8_t bytes[15];
    in.encode(bytes);
    cfg.hasSchedule = 1;
    cfg.schedDays = bytes[0];
    for (uint8_t d = 0; d < 7; d++) {
        cfg.schedHour[d] = bytes[1 + d * 2];
        cfg.schedMinute[d] = bytes[2 + d * 2];
    }
    cfg.cfgVersion = version;
}

// ---------------------------------------------------------------------------
// RTC memory state
// ---------------------------------------------------------------------------

inline uint32_t RtcStore::computeCrc(const RtcState& r) {
    return crc32(reinterpret_cast<const uint8_t*>(&r), offsetof(RtcState, crc));
}

inline bool RtcStore::load() {
    RtcState tmp;
    if (ESP.rtcUserMemoryRead(RTC_OFFSET, reinterpret_cast<uint32_t*>(&tmp), sizeof(tmp)) &&
        tmp.magic == RTC_MAGIC && tmp.crc == computeCrc(tmp)) {
        s = tmp;
        return true;
    }
    memset(&s, 0, sizeof(s));
    s.magic = RTC_MAGIC;
    return false;
}

inline void RtcStore::save() {
    s.magic = RTC_MAGIC;
    s.crc = computeCrc(s);
    ESP.rtcUserMemoryWrite(RTC_OFFSET, reinterpret_cast<uint32_t*>(&s), sizeof(s));
}

} // namespace ArduRoombaAuto

#endif
