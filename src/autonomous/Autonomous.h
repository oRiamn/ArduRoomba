/**
 * @file Autonomous.h
 * @brief Low-power, cloud-configured Roomba controller for the ESP-01 (ESP8266)
 *
 * Cycle (constants in Config.h, overridable with #define before including
 * <ArduRoombaAutonomous.h>):
 *   sleep SLEEP_MIN (60 min)  ->  awake AWAKE_MIN (5 min)  ->  sleep ...
 * "sleep" is light sleep by default (no hardware modification) or deep sleep
 * with #define DEEP_SLEEP 1 (needs GPIO16 wired to RST).
 *
 * While awake the ESP:
 *   1. connects to the Wi-Fi saved in flash,
 *   2. downloads its configuration from the user's server
 *      (current time, cleaning schedule, reset request),
 *   3. "notes" it in flash and programs the Roomba over the Open Interface
 *      (opcode 168 = set clock, opcode 167 = set weekly schedule),
 *   4. serves a password-protected admin page on the LAN until the window ends.
 *
 * First start / after a reset: the ESP opens the hotspot "<robot name>-setup" so the
 * Wi-Fi, the server address and an admin password can be entered.
 *
 * Header-only: everything is compiled into the sketch that includes
 * <ArduRoombaAutonomous.h>, so other sketches/boards are unaffected.
 */
#ifndef ARDUROOMBA_AUTONOMOUS_RUNNER_H
#define ARDUROOMBA_AUTONOMOUS_RUNNER_H

#include <Arduino.h>
#include <ESP8266WiFi.h>
#include "Config.h"
#include "Storage.h"
#include "Portal.h"
#include "CloudSync.h"
#include "RoombaLink.h"

namespace ArduRoombaAuto {

class Runner {
public:
    Runner() : _portal(_storage, _rtc) {}

    /// Runs wake-up cycles forever (waiting between them with deep sleep or
    /// light sleep, see DEEP_SLEEP). Never returns.
    void run() {
        _storage.load();
        const bool warmBoot = _rtc.load();  // false after a power loss / first flash
        if (!warmBoot) {
            _rtc.s.wakesSinceRoomba = 255;  // force programming of the Roomba
        }

        for (;;) {
            _rtc.s.wakeCount++;
            if (!_storage.hasNetworkConfig()) {
                runSetupPortal();
            } else {
                runCycle();
            }
            sleepUntilNextWake();  // deep sleep: never returns (the chip reboots)
        }
    }

private:
    static constexpr uint32_t MS_PER_MIN = 60000UL;

    Storage _storage;
    RtcStore _rtc;
    Portal _portal;
    RoombaLink _roomba;

    // ---------------------------------------------------------------------
    // Helpers
    // ---------------------------------------------------------------------

#if DEEP_SLEEP
    // Deep sleep: the ESP pulls GPIO16 low after SLEEP_MIN minutes, which resets
    // it through the GPIO16 -> RST wire. Does not return.
    void sleepUntilNextWake() {
        _rtc.save();
        WiFi.disconnect(true);
        WiFi.mode(WIFI_OFF);
        uint64_t us = (uint64_t)SLEEP_MIN * 60ULL * 1000000ULL;
        uint64_t maxUs = ESP.deepSleepMax();
        if (us > maxUs) us = maxUs;
        ESP.deepSleep(us, WAKE_RF_DEFAULT);
        // deepSleep() returns before the chip actually powers down
        for (;;) delay(100);
    }
#else
    // Light sleep: nothing to solder. The ESP stays associated with the access
    // point and delay() puts the CPU and the radio to sleep between beacons.
    void sleepUntilNextWake() {
        _rtc.save();
        _portal.stop();
        if (WiFi.status() == WL_CONNECTED) {
            WiFi.setSleepMode(WIFI_LIGHT_SLEEP, LIGHT_SLEEP_LISTEN_INTERVAL);
        } else {
            WiFi.mode(WIFI_OFF);  // not connected: no radio at all until the next window
        }
        const uint32_t start = millis();
        const uint32_t total = (uint32_t)SLEEP_MIN * MS_PER_MIN;
        while (millis() - start < total) {
            delay(10000);  // the SDK sleeps during delay(); the watchdog is fed
        }
    }
#endif

    // Keeps the portal running for `minutes` from now, extended while somebody
    // is actively using the page.
    void servePortalUntil(uint32_t minutes) {
        const uint32_t start = millis();
        const uint32_t duration = minutes * MS_PER_MIN;
        for (;;) {
            _portal.handle();
            const uint32_t now = millis();
            const bool active = _portal.lastActivity() != 0 && (now - _portal.lastActivity()) < 60000UL;
            if (now - start >= duration && !active) break;
            delay(2);
        }
    }

    void runSetupPortal() {
        _portal.beginAP();
        servePortalUntil(AP_WINDOW_MIN);
        _portal.stop();
    }

    bool connectWifi() {
        WiFi.persistent(false);
        WiFi.mode(WIFI_STA);
        // Modem sleep while awake: the admin page stays responsive.
        WiFi.setSleepMode(WIFI_MODEM_SLEEP);
        WiFi.hostname(_storage.hostname());

        const StoredConfig& c = _storage.cfg;

        // Light sleep keeps the association: nothing to do.
        if (WiFi.status() == WL_CONNECTED && WiFi.SSID() == String(c.wifiSsid)) {
            _rtc.s.channel = (uint8_t)WiFi.channel();
            memcpy(_rtc.s.bssid, WiFi.BSSID(), 6);
            return true;
        }

        // Fast path: reuse channel + BSSID cached in RTC memory (saves seconds of radio time).
        if (_rtc.s.channel != 0) {
            WiFi.begin(c.wifiSsid, c.wifiPass, _rtc.s.channel, _rtc.s.bssid, true);
            uint32_t t0 = millis();
            while (WiFi.status() != WL_CONNECTED && millis() - t0 < 6000UL) delay(50);
            if (WiFi.status() != WL_CONNECTED) {
                WiFi.disconnect();
                _rtc.s.channel = 0;
            }
        }
        if (WiFi.status() != WL_CONNECTED) {
            WiFi.begin(c.wifiSsid, c.wifiPass);
            uint32_t t0 = millis();
            while (WiFi.status() != WL_CONNECTED && millis() - t0 < 20000UL) delay(50);
        }
        if (WiFi.status() != WL_CONNECTED) return false;

        _rtc.s.channel = (uint8_t)WiFi.channel();
        memcpy(_rtc.s.bssid, WiFi.BSSID(), 6);
        return true;
    }

    static bool sameSchedule(const ArduRoomba::ScheduleData& a, const ArduRoomba::ScheduleData& b) {
        uint8_t x[15], y[15];
        a.encode(x);
        b.encode(y);
        return memcmp(x, y, sizeof(x)) == 0;
    }

    // If the Roomba was never programmed, fall back on the last configuration
    // kept in flash (it keeps its own clock and schedule otherwise).
    void applyStoredScheduleIfNeeded() {
        if (!_rtc.s.roombaOk && _storage.cfg.hasSchedule) {
            ServerConfig fallback;
            fallback.hasSchedule = true;
            _storage.getSchedule(fallback.schedule);
            _rtc.s.roombaOk = _roomba.apply(fallback) ? 1 : 0;
        }
    }

    // Handles a failed sync. The setup hotspot is reopened so a wrong Wi-Fi
    // password / server address can be corrected:
    //  - at once when it is the very first attempt after the setup page was saved,
    //  - after MAX_SYNC_FAILURES failures in a row otherwise.
    // Returns true if the hotspot was shown (the Wi-Fi connection is then closed).
    bool onSyncFailure(int16_t status) {
        _rtc.s.lastStatus = status;
        if (_rtc.s.failCount < 255) _rtc.s.failCount++;
        if (_rtc.s.justConfigured) {
            _rtc.s.failCount = MAX_SYNC_FAILURES;
        }
        _rtc.s.justConfigured = 0;
        if (_rtc.s.failCount >= MAX_SYNC_FAILURES) {
            _rtc.s.failCount = 0;
            _rtc.save();
            runSetupPortal();
            return true;
        }
        return false;
    }

    // ---------------------------------------------------------------------
    // One awake cycle
    // ---------------------------------------------------------------------

    void runCycle() {
        if (!connectWifi()) {
            applyStoredScheduleIfNeeded();
            onSyncFailure(SYNC_WIFI_FAIL);
            return;
        }

        ServerConfig sc;
        SyncStatus st = CloudSync::fetch(_storage.cfg, _storage.cfg.cfgVersion, sc, _rtc.s.lastHttpCode);

        if (st != SYNC_OK) {
            applyStoredScheduleIfNeeded();
            if (!onSyncFailure(st)) {
                // Still serve the admin page so the settings can be fixed from the LAN.
                _portal.beginLAN();
                servePortalUntil(AWAKE_MIN);
            }
            return;
        }

        // --- reset requested by the server: change Wi-Fi / server ----------
        // (the server answers {"version": n, "reset": true} instead of a configuration)
        if (sc.reset) {
            CloudSync::ackReset(_storage.cfg);  // so the request does not loop forever
            _storage.wipeNetwork();
            _storage.save();
            _rtc.s.failCount = 0;
            _rtc.s.lastStatus = SYNC_NONE;
            _rtc.s.channel = 0;
            _rtc.save();
            ESP.restart();  // comes back up without config -> setup hotspot
        }

        _rtc.s.lastStatus = SYNC_OK;
        _rtc.s.failCount = 0;
        _rtc.s.justConfigured = 0;

        // --- remember the configuration in flash ---------------------------
        ArduRoomba::ScheduleData stored;
        _storage.getSchedule(stored);
        const bool scheduleChanged = sc.hasSchedule &&
            (!_storage.cfg.hasSchedule || !sameSchedule(stored, sc.schedule));
        const bool versionChanged = sc.hasVersion && sc.version != _storage.cfg.cfgVersion;

        if (sc.hasSchedule) {
            _storage.setSchedule(sc.schedule, sc.hasVersion ? sc.version : _storage.cfg.cfgVersion);
        } else if (sc.hasVersion) {
            _storage.cfg.cfgVersion = sc.version;
        }
        _storage.save();  // writes flash only if something changed

        // --- program the Roomba (only when needed: waking it costs energy) -
        if (_rtc.s.wakesSinceRoomba < 255) _rtc.s.wakesSinceRoomba++;
        const bool due = !_rtc.s.roombaOk || scheduleChanged || versionChanged ||
                         _rtc.s.wakesSinceRoomba >= ROOMBA_RESYNC_EVERY_WAKES;

        if (due && (sc.hasNow || sc.hasSchedule || _storage.cfg.hasSchedule)) {
            if (!sc.hasSchedule && _storage.cfg.hasSchedule) {
                sc.hasSchedule = true;
                _storage.getSchedule(sc.schedule);
            }
            if (_roomba.apply(sc)) {
                _rtc.s.roombaOk = 1;
                _rtc.s.wakesSinceRoomba = 0;
            } else {
                _rtc.s.roombaOk = 0;
            }
        }
        _rtc.save();

        // --- admin window --------------------------------------------------
        _portal.beginLAN();
        servePortalUntil(AWAKE_MIN);
    }
};

/// Runs the whole autonomous firmware. Call it from setup(); it never returns.
inline void run() {
    static Runner runner;
    runner.run();
}

} // namespace ArduRoombaAuto

#endif
