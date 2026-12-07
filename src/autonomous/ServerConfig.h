#ifndef ARDUROOMBA_AUTONOMOUS_SERVERCONFIG_H
#define ARDUROOMBA_AUTONOMOUS_SERVERCONFIG_H

#include <stdint.h>
#include <stddef.h>
#include <string.h>
#include <stdio.h>
#include <ctype.h>
#include <ArduinoJson.h>
#include "../ArduRoombaTypes.h"
#include "Config.h"

namespace ArduRoombaAuto {

/**
 * @file ServerConfig.h
 * @brief Parsing of the JSON configuration returned by the user's server
 *
 * The same endpoint answers either (all keys optional):
 * @code
 * {
 *   "version":  12,
 *   "now":      {"day": 3, "hour": 14, "minute": 22},   // or "day":"wed"
 *   "schedule": { "sun": {"hour": 10, "minute": 0,  "enabled": true},
 *                 "mon": {"hour": 10, "minute": 0,  "enabled": false},
 *                 ... one key per weekday: "sun".."sat" }
 * }
 * @endcode
 * or, when the robot must forget its Wi-Fi/server settings:
 * @code
 * { "version": 12, "reset": true }
 * @endcode
 * (the "reset" key is only ever present when it is true; when it is, the
 * other keys are ignored).
 * - "now" is the LOCAL time of the robot (the server handles time zone / DST).
 * - "schedule": one object per day with hour, minute and enabled (all
 *   mandatory). Days that are not listed are disabled; {} disables scheduled
 *   cleaning. A missing "schedule" keeps the previously stored schedule.
 * - The Roomba supports a single start time per weekday.
 *
 * This file has no ESP dependency so it can be unit-tested on a PC.
 */

struct ServerConfig {
    bool hasNow = false;
    uint8_t day = 0;        // 0 = Sunday ... 6 = Saturday
    uint8_t hour = 0;
    uint8_t minute = 0;

    bool hasSchedule = false;
    ArduRoomba::ScheduleData schedule;

    bool hasVersion = false;
    uint32_t version = 0;

    bool reset = false;     // the server asks the robot to forget its Wi-Fi/server settings
};

/// Parses and validates the JSON. Returns false on malformed or out-of-range data.
inline bool parseServerConfig(const char* json, size_t length, ServerConfig& out);

/// Robot name sent to the server as `id`: 1 to 32 characters among letters,
/// digits, '.', '_' and '-' (so it can go in a URL without any encoding).
inline bool validDeviceName(const char* name) {
    if (name == nullptr) return false;
    const size_t n = strlen(name);
    if (n < 1 || n > 32) return false;
    for (size_t i = 0; i < n; i++) {
        const char c = name[i];
        const bool ok = (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') ||
                        (c >= '0' && c <= '9') || c == '.' || c == '_' || c == '-';
        if (!ok) return false;
    }
    return true;
}

// Accepts "0".."6", or an English day name / 3-letter abbreviation ("sun".."sat").
static inline bool parseDayName(const char* s, uint8_t& day) {
    if (s == nullptr || strlen(s) < 1) return false;
    if (s[0] >= '0' && s[0] <= '6' && s[1] == 0) {
        day = (uint8_t)(s[0] - '0');
        return true;
    }
    if (strlen(s) < 3) return false;
    static const char* const names[7] = {"sun", "mon", "tue", "wed", "thu", "fri", "sat"};
    char key[4] = {(char)tolower(s[0]), (char)tolower(s[1]), (char)tolower(s[2]), 0};
    for (uint8_t i = 0; i < 7; i++) {
        if (strcmp(key, names[i]) == 0) {
            day = i;
            return true;
        }
    }
    return false;
}

// Accepts 0..6 or a day name (see parseDayName).
static inline bool parseDay(JsonVariantConst v, uint8_t& day) {
    if (v.is<int>()) {
        int d = v.as<int>();
        if (d < 0 || d > 6) return false;
        day = (uint8_t)d;
        return true;
    }
    if (v.is<const char*>()) return parseDayName(v.as<const char*>(), day);
    return false;
}

// Reads the integer fields "hour" (0-23) and "minute" (0-59) of an object.
static inline bool readHourMinute(JsonVariantConst obj, uint8_t& hour, uint8_t& minute) {
    if (!obj["hour"].is<int>() || !obj["minute"].is<int>()) return false;
    int h = obj["hour"].as<int>();
    int m = obj["minute"].as<int>();
    if (h < 0 || h > 23 || m < 0 || m > 59) return false;
    hour = (uint8_t)h;
    minute = (uint8_t)m;
    return true;
}

inline bool parseServerConfig(const char* json, size_t length, ServerConfig& out) {
    if (json == nullptr || length == 0) return false;

    JsonDocument doc;
    if (deserializeJson(doc, json, length) != DeserializationError::Ok) return false;
    if (!doc.is<JsonObjectConst>()) return false;

    out = ServerConfig();

    // --- version ---------------------------------------------------------
    if (doc["version"].is<unsigned long>()) {
        out.hasVersion = true;
        out.version = doc["version"].as<unsigned long>();
    }

    // --- reset: {"version": n, "reset": true} replaces the configuration --
    if (doc["reset"].is<bool>() && doc["reset"].as<bool>()) {
        out.reset = true;
        return true;
    }

    // --- clock -----------------------------------------------------------
    JsonVariantConst now = doc["now"];
    if (!now.isNull()) {
        uint8_t d, h, m;
        if (!parseDay(now["day"], d) || !readHourMinute(now, h, m)) return false;
        out.hasNow = true;
        out.day = d;
        out.hour = h;
        out.minute = m;
    }

    // --- schedule --------------------------------------------------------
    JsonVariantConst sched = doc["schedule"];
    if (!sched.isNull()) {
        if (!sched.is<JsonObjectConst>()) return false;
        out.hasSchedule = true;
        for (JsonPairConst kv : sched.as<JsonObjectConst>()) {
            uint8_t d, h, m;
            if (!parseDayName(kv.key().c_str(), d)) return false;
            JsonVariantConst entry = kv.value();
            if (!readHourMinute(entry, h, m)) return false;
            // "enabled" is mandatory so that a typo cannot silently enable a day
            if (!entry["enabled"].is<bool>()) return false;
            out.schedule.setDayTime(d, h, m);
            out.schedule.setDayEnabled(d, entry["enabled"].as<bool>());
        }
    }
    return true;
}

} // namespace ArduRoombaAuto

#endif
