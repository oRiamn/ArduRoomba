#ifndef ARDUROOMBA_AUTONOMOUS_CLOUDSYNC_H
#define ARDUROOMBA_AUTONOMOUS_CLOUDSYNC_H

#include <Arduino.h>
#include <ESP8266WiFi.h>
#include <ESP8266HTTPClient.h>
#include <WiFiClientSecure.h>
#include "Config.h"
#include "Storage.h"
#include "ServerConfig.h"

namespace ArduRoombaAuto {

/**
 * @file CloudSync.h
 * @brief Talks to the user's server over HTTP(S)
 *
 *   GET /config?id=<robot name>&v=<known version>
 *       -> either the configuration or {"version": n, "reset": true}
 *          (see ServerConfig.h)
 *   GET /config?id=<robot name>&reset_ack=1
 *       -> acknowledges a reset so the server stops asking for it
 */

class CloudSync {
public:
    /// GET <host>:<port>/config?id=<robot name>&v=<known version>
    /// Returns SYNC_OK, SYNC_HTTP_FAIL or SYNC_JSON_FAIL. Wi-Fi must be connected.
    static SyncStatus fetch(const StoredConfig& cfg, uint32_t knownVersion,
                            ServerConfig& out, int16_t& httpCode);

    /// Tells the server the reset request was received (adds reset_ack=1),
    /// so it stops asking for it. Returns true on HTTP 2xx.
    static bool ackReset(const StoredConfig& cfg);

    /// Identity sent to the server: the name given to the robot in its setup
    /// page, or the hex ESP chip id when no name was set.
    static String deviceId(const StoredConfig& cfg);

private:
    static int request(const StoredConfig& cfg, const char* path, const char* method,
                       String& body);
    static int perform(HTTPClient& http, const String& id, const char* method, String& body);
};

static const size_t MAX_BODY = 4096;

inline String CloudSync::deviceId(const StoredConfig& cfg) {
    if (validDeviceName(cfg.deviceName)) {
        return String(cfg.deviceName);
    }
    char buf[9];
    snprintf(buf, sizeof(buf), "%08x", ESP.getChipId());
    return String(buf);
}

// Sends the request on an already begun HTTPClient. Returns the HTTP status
// code (or a negative HTTPClient error); the body is stored on HTTP 200.
inline int CloudSync::perform(HTTPClient& http, const String& id, const char* method, String& body) {
    http.addHeader("X-Device-Id", id);
    http.addHeader("Accept", "application/json");
    int code = http.sendRequest(method);
    if (code == HTTP_CODE_OK) {
        int size = http.getSize();
        if (size > (int)MAX_BODY) {
            code = HTTPC_ERROR_TOO_LESS_RAM;
        } else {
            body = http.getString();
        }
    }
    http.end();
    return code;
}

inline int CloudSync::request(const StoredConfig& cfg, const char* path, const char* method,
                              String& body) {
    HTTPClient http;
    http.setTimeout(CLOUD_TIMEOUT_MS);
    http.useHTTP10(true);  // no chunked transfer: simpler and lighter
    http.setReuse(false);

    if (cfg.serverTls) {
        WiFiClientSecure client;
        client.setBufferSizes(1024, 512);  // keep RAM usage low on the ESP-01
        if (strlen(CLOUD_TLS_FINGERPRINT) > 0) {
            client.setFingerprint(CLOUD_TLS_FINGERPRINT);
        } else {
            client.setInsecure();
        }
        if (!http.begin(client, cfg.serverHost, cfg.serverPort, path, true)) {
            return HTTPC_ERROR_CONNECTION_FAILED;
        }
        return perform(http, deviceId(cfg), method, body);
    }

    WiFiClient client;
    if (!http.begin(client, cfg.serverHost, cfg.serverPort, path, false)) {
        return HTTPC_ERROR_CONNECTION_FAILED;
    }
    return perform(http, deviceId(cfg), method, body);
}

inline SyncStatus CloudSync::fetch(const StoredConfig& cfg, uint32_t knownVersion,
                            ServerConfig& out, int16_t& httpCode) {
    String path = String(CLOUD_PATH) + "?id=" + deviceId(cfg) + "&v=" + String(knownVersion);
    String body;
    int code = request(cfg, path.c_str(), "GET", body);
    httpCode = (int16_t)code;
    if (code != HTTP_CODE_OK) {
        return SYNC_HTTP_FAIL;
    }
    if (body.length() == 0 || body.length() > MAX_BODY) {
        return SYNC_JSON_FAIL;
    }
    return parseServerConfig(body.c_str(), body.length(), out) ? SYNC_OK : SYNC_JSON_FAIL;
}

inline bool CloudSync::ackReset(const StoredConfig& cfg) {
    String path = String(CLOUD_PATH) + "?id=" + deviceId(cfg) + "&reset_ack=1";
    String body;
    int code = request(cfg, path.c_str(), "GET", body);
    return code >= 200 && code < 300;
}

} // namespace ArduRoombaAuto

#endif
