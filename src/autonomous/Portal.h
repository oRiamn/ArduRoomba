#ifndef ARDUROOMBA_AUTONOMOUS_PORTAL_H
#define ARDUROOMBA_AUTONOMOUS_PORTAL_H

#include <Arduino.h>
#include <ESP8266WiFi.h>
#include <ESP8266WebServer.h>
#include <ESP8266mDNS.h>
#include <DNSServer.h>
#include "Config.h"
#include "Storage.h"
#include "ServerConfig.h"

namespace ArduRoombaAuto {

/**
 * @file Portal.h
 * @brief Web UI: setup hotspot (AP) and password-protected admin page (LAN)
 *
 * - AP mode  : the ESP creates the hotspot "<robot name>-setup" with a captive
 *              page to enter Wi-Fi, server address and admin password.
 *              If an admin password already exists (after a reset) the page
 *              asks for it, so a neighbour cannot take over the robot.
 * - LAN mode : during the awake window the same page is served on the home
 *              network (http://roomba.local/) behind HTTP Basic auth
 *              (user "admin") to change the settings or reset.
 */

class Portal {
public:
    Portal(Storage& storage, RtcStore& rtc);

    /// Starts the setup hotspot + captive portal.
    void beginAP();
    /// Starts the admin page on the already-connected Wi-Fi.
    void beginLAN();
    /// Must be called often from loop().
    void handle();
    /// Stops the web server (and the hotspot / mDNS), so the ESP can go back to
    /// light sleep while staying connected. begin*() can be called again later.
    void stop();

    /// Millis timestamp of the last HTTP request (0 if none yet).
    uint32_t lastActivity() const { return _lastActivity; }

private:
    Storage& _storage;
    RtcStore& _rtc;
    ESP8266WebServer _server;
    DNSServer _dns;
    bool _ap;
    bool _started;
    bool _routesDone;
    uint32_t _restartAt;
    uint32_t _lastActivity;

    void setupRoutes();
    bool authorized();
    bool authRequired() const;
    void handleRoot();
    void handleSave();
    void handleReset();
    void handleNotFound();
    void sendPage(const String& body);
    void scheduleRestart(uint32_t delayMs);
    String networkOptions();
    String statusBlock();
};

inline String htmlEscape(const String& in);
inline const char* syncStatusText(int16_t status);

static const char* const DAY_NAMES[7] = {"Dim", "Lun", "Mar", "Mer", "Jeu", "Ven", "Sam"};

inline String htmlEscape(const String& in) {
    String out;
    out.reserve(in.length() + 8);
    for (size_t i = 0; i < in.length(); i++) {
        char c = in[i];
        switch (c) {
            case '&': out += F("&amp;"); break;
            case '<': out += F("&lt;"); break;
            case '>': out += F("&gt;"); break;
            case '"': out += F("&quot;"); break;
            case '\'': out += F("&#39;"); break;
            default: out += c;
        }
    }
    return out;
}

inline const char* syncStatusText(int16_t status) {
    switch (status) {
        case SYNC_OK:        return "OK";
        case SYNC_WIFI_FAIL: return "Wi-Fi injoignable";
        case SYNC_HTTP_FAIL: return "Serveur injoignable / erreur HTTP";
        case SYNC_JSON_FAIL: return "Reponse du serveur invalide";
        case SYNC_NO_CONFIG: return "Pas de configuration";
        default:             return "Aucune synchronisation";
    }
}

// Minimal Base64 decoder (for the HTTP Basic Authorization header).
static inline String base64Decode(const String& in) {
    String out;
    uint32_t acc = 0;
    int bits = 0;
    for (size_t i = 0; i < in.length(); i++) {
        char c = in[i];
        int v;
        if (c >= 'A' && c <= 'Z') v = c - 'A';
        else if (c >= 'a' && c <= 'z') v = c - 'a' + 26;
        else if (c >= '0' && c <= '9') v = c - '0' + 52;
        else if (c == '+') v = 62;
        else if (c == '/') v = 63;
        else continue;  // padding / whitespace
        acc = (acc << 6) | (uint32_t)v;
        bits += 6;
        if (bits >= 8) {
            bits -= 8;
            out += (char)((acc >> bits) & 0xFF);
        }
    }
    return out;
}

Portal::Portal(Storage& storage, RtcStore& rtc)
    : _storage(storage), _rtc(rtc), _server(80), _ap(false), _started(false),
      _routesDone(false), _restartAt(0), _lastActivity(0) {}

inline void Portal::setupRoutes() {
    if (!_routesDone) {
        // The "Authorization" header is always collected by ESP8266WebServer.
        _server.on("/", HTTP_GET, [this]() { handleRoot(); });
        _server.on("/save", HTTP_POST, [this]() { handleSave(); });
        _server.on("/reset", HTTP_POST, [this]() { handleReset(); });
        _server.onNotFound([this]() { handleNotFound(); });
        _routesDone = true;
    }
    _server.begin();
    _lastActivity = 0;
    _started = true;
}

inline void Portal::stop() {
    if (!_started) return;
    _server.stop();
    if (_ap) {
        _dns.stop();
        WiFi.softAPdisconnect(true);
        WiFi.mode(WIFI_STA);
    } else {
        MDNS.end();
    }
    _started = false;
}

inline void Portal::beginAP() {
    _ap = true;
    WiFi.persistent(false);
    WiFi.mode(WIFI_AP_STA);  // STA half is needed to scan for networks
    WiFi.disconnect();
    String pass = CONFIG_AP_PASSWORD;
    if (pass.length() >= 8) {
        WiFi.softAP(_storage.apSsid().c_str(), pass.c_str());
    } else {
        WiFi.softAP(_storage.apSsid().c_str());
    }
    _dns.start(53, "*", WiFi.softAPIP());
    setupRoutes();
}

inline void Portal::beginLAN() {
    _ap = false;
    MDNS.begin(_storage.hostname());
    MDNS.addService("http", "tcp", 80);
    setupRoutes();
}

inline void Portal::handle() {
    if (!_started) return;
    if (_ap) _dns.processNextRequest();
    _server.handleClient();
    if (!_ap) MDNS.update();
    if (_restartAt != 0 && (int32_t)(millis() - _restartAt) >= 0) {
        ESP.restart();
    }
}

inline void Portal::scheduleRestart(uint32_t delayMs) {
    _restartAt = millis() + delayMs;
    if (_restartAt == 0) _restartAt = 1;
}

// Admin password is required on the LAN, and in AP mode once one has been set.
inline bool Portal::authRequired() const {
    return !_ap || _storage.hasAdminPassword();
}

inline bool Portal::authorized() {
    _lastActivity = millis();
    if (!authRequired()) return true;

    String h = _server.header("Authorization");
    if (h.startsWith("Basic ")) {
        String creds = base64Decode(h.substring(6));
        int sep = creds.indexOf(':');
        if (sep > 0 && creds.substring(0, sep) == "admin" &&
            _storage.checkAdminPassword(creds.substring(sep + 1))) {
            return true;
        }
        delay(1000);  // slow down brute force attempts
    }
    _server.requestAuthentication(BASIC_AUTH, "Roomba");
    return false;
}

inline void Portal::sendPage(const String& body) {
    String page;
    page.reserve(body.length() + 700);
    page += F("<!doctype html><html><head><meta charset=utf-8>"
              "<meta name=viewport content='width=device-width,initial-scale=1'>"
              "<title>Roomba</title><style>"
              "body{font-family:sans-serif;max-width:30em;margin:1em auto;padding:0 1em}"
              "label{display:block;margin-top:.8em;font-weight:600}"
              "input{width:100%;box-sizing:border-box;padding:.5em;margin-top:.2em}"
              "input[type=checkbox]{width:auto}button{margin-top:1.2em;padding:.7em 1.2em}"
              ".s{background:#f2f2f2;padding:.6em 1em;border-radius:6px}"
              ".d{color:#b00}small{color:#666}</style></head><body>");
    page += body;
    page += F("</body></html>");
    _server.sendHeader(F("Cache-Control"), F("no-store"));
    _server.send(200, F("text/html; charset=utf-8"), page);
}

inline String Portal::networkOptions() {
    String out;
    int n = WiFi.scanNetworks();
    if (n > 15) n = 15;
    for (int i = 0; i < n; i++) {
        out += F("<option value=\"");
        out += htmlEscape(WiFi.SSID(i));
        out += F("\">");
    }
    WiFi.scanDelete();
    return out;
}

inline String Portal::statusBlock() {
    const StoredConfig& c = _storage.cfg;
    String s;
    s += F("<div class=s><b>Etat</b><br>");
    s += F("Derniere synchro : ");
    s += syncStatusText(_rtc.s.lastStatus);
    if (_rtc.s.lastHttpCode != 0) {
        s += F(" (HTTP ");
        s += String(_rtc.s.lastHttpCode);
        s += ')';
    }
    s += F("<br>Reveils depuis la mise sous tension : ");
    s += String(_rtc.s.wakeCount);
    s += F("<br>Echecs consecutifs : ");
    s += String(_rtc.s.failCount);
    s += F("<br>Version de config : ");
    s += String(c.cfgVersion);
    s += F("<br>Roomba programme : ");
    s += _rtc.s.roombaOk ? F("oui") : F("non / inconnu");
    s += F("<br>Planning memorise : ");
    if (c.hasSchedule && (c.schedDays & 0x7F)) {
        for (uint8_t d = 0; d < 7; d++) {
            if (c.schedDays & (1 << d)) {
                char t[16];
                snprintf(t, sizeof(t), " %s %02u:%02u", DAY_NAMES[d], c.schedHour[d], c.schedMinute[d]);
                s += t;
            }
        }
    } else {
        s += F("aucun");
    }
    s += F("<br>Nom du robot : ");
    s += htmlEscape(validDeviceName(c.deviceName) ? String(c.deviceName)
                                                  : String(ESP.getChipId(), HEX));
    s += F("<br>ID de la puce : ");
    s += htmlEscape(String(ESP.getChipId(), HEX));
    s += F("<br><small>La page n'est joignable que pendant la fenetre d'eveil (");
    s += String(AWAKE_MIN);
    s += F(" min toutes les ");
    s += String(SLEEP_MIN + AWAKE_MIN);
    s += F(" min).</small></div>");
    return s;
}

inline void Portal::handleRoot() {
    if (!authorized()) return;
    const StoredConfig& c = _storage.cfg;
    const bool tls = c.serverTls != 0;

    String b;
    b.reserve(2600);
    b += F("<h2>Roomba autonome</h2>");
    if (!_ap) b += statusBlock();

    b += F("<form method=POST action=/save>");
    b += F("<h3>Nom du robot</h3><label>Nom (identifie ce robot aupres du serveur)"
           "<input name=name maxlength=32 pattern=\"[A-Za-z0-9._-]{1,32}\" placeholder=\"");
    b += htmlEscape(String(ESP.getChipId(), HEX));
    b += F("\" value=\"");
    b += htmlEscape(c.deviceName);
    b += F("\"></label><small>Lettres, chiffres, . _ - (32 max). Vide = identifiant de la puce. "
           "Chaque nom a sa propre configuration sur le serveur.</small>");
    b += F("<h3>Wi-Fi (box)</h3><label>SSID<input name=ssid list=nets maxlength=32 required value=\"");
    b += htmlEscape(c.wifiSsid);
    b += F("\"></label><datalist id=nets>");
    if (_ap) b += networkOptions();
    b += F("</datalist><label>Mot de passe Wi-Fi<input type=password name=wpass maxlength=64 "
           "placeholder=\"");
    b += c.wifiSsid[0] ? F("(inchange si vide et SSID identique)") : F("");
    b += F("\"></label>");

    b += F("<h3>Serveur de configuration</h3><label>Nom de domaine ou IP<input name=host maxlength=63 required value=\"");
    b += htmlEscape(c.serverHost);
    b += F("\"></label><label>Port<input name=port type=number min=1 max=65535 required value=\"");
    b += String(c.serverPort ? c.serverPort : 443);
    b += F("\"></label><label><input type=checkbox name=tls value=1");
    b += tls ? F(" checked") : F("");
    b += F("> HTTPS</label>");

    b += F("<h3>Mot de passe administrateur</h3>");
    if (!_storage.hasAdminPassword()) {
        b += F("<label>Nouveau mot de passe (6 caracteres min.)<input type=password name=apass minlength=6 maxlength=64 required></label>"
               "<label>Confirmation<input type=password name=apass2 minlength=6 maxlength=64 required></label>");
    } else {
        b += F("<label>Nouveau mot de passe (laisser vide pour conserver)<input type=password name=apass maxlength=64></label>"
               "<label>Confirmation<input type=password name=apass2 maxlength=64></label>");
    }
    b += F("<button type=submit>Enregistrer</button></form>");

    if (_storage.hasNetworkConfig()) {
        b += F("<form method=POST action=/reset onsubmit=\"return confirm('Effacer le Wi-Fi et le serveur ?')\">"
               "<h3>Reinitialisation</h3><small>Efface le Wi-Fi et le serveur, puis rouvre le hotspot '");
        b += htmlEscape(_storage.apSsid());
        b += F("'. Le mot de passe administrateur est conserve.</small><br>"
               "<button class=d type=submit>Reinitialiser la connexion</button></form>");
    }
    sendPage(b);
}

inline void Portal::handleSave() {
    if (!authorized()) return;

    String name = _server.arg("name");
    String ssid = _server.arg("ssid");
    String wpass = _server.arg("wpass");
    String host = _server.arg("host");
    long port = _server.arg("port").toInt();
    bool tls = _server.hasArg("tls");
    String apass = _server.arg("apass");
    String apass2 = _server.arg("apass2");

    name.trim();
    ssid.trim();
    host.trim();
    // Strip a scheme or path if the user pasted a full URL.
    int scheme = host.indexOf("://");
    if (scheme >= 0) host = host.substring(scheme + 3);
    int slash = host.indexOf('/');
    if (slash >= 0) host = host.substring(0, slash);

    String err;
    if (name.length() > 0 && !validDeviceName(name.c_str()))
        err = F("Nom du robot invalide (1 a 32 caracteres : lettres, chiffres, . _ -).");
    else if (ssid.length() == 0 || ssid.length() > 32) err = F("SSID invalide (1 a 32 caracteres).");
    else if (wpass.length() > 64 || (wpass.length() > 0 && wpass.length() < 8))
        err = F("Mot de passe Wi-Fi invalide (8 a 64 caracteres, ou vide).");
    else if (host.length() == 0 || host.length() > 63) err = F("Nom de domaine / IP invalide.");
    else if (port < 1 || port > 65535) err = F("Port invalide.");
    else if (!_storage.hasAdminPassword() && apass.length() < 6)
        err = F("Le mot de passe administrateur (6 caracteres min.) est obligatoire.");
    else if (apass.length() > 0 && (apass.length() < 6 || apass.length() > 64))
        err = F("Mot de passe administrateur invalide (6 a 64 caracteres).");
    else if (apass != apass2) err = F("Les mots de passe administrateur ne correspondent pas.");

    if (err.length() > 0) {
        String page = F("<h2>Erreur</h2><p>");
        page += htmlEscape(err);
        page += F("</p><p><a href=/>Retour</a></p>");
        sendPage(page);
        return;
    }

    // Empty Wi-Fi password keeps the stored one only when the SSID is unchanged.
    if (wpass.length() == 0 && ssid == String(_storage.cfg.wifiSsid)) {
        wpass = _storage.cfg.wifiPass;
    }
    _storage.setDeviceName(name);
    _storage.setNetwork(ssid, wpass, host, (uint16_t)port, tls);
    if (apass.length() > 0) _storage.setAdminPassword(apass);
    _storage.cfg.cfgVersion = 0;  // force the Roomba to be reprogrammed on next sync

    if (!_storage.save()) {
        sendPage(F("<h2>Erreur</h2><p>Ecriture en flash impossible.</p>"));
        return;
    }
    _rtc.s.failCount = 0;
    _rtc.s.lastStatus = SYNC_NONE;
    _rtc.s.wakesSinceRoomba = 255;  // reprogram the Roomba at the next wake-up
    _rtc.s.channel = 0;             // forget the cached AP channel
    _rtc.s.justConfigured = 1;      // if the first connection fails, reopen this page right away
    _rtc.save();

    sendPage(F("<h2>Configuration enregistree</h2><p>Le module redemarre et se connecte a votre box...</p>"));
    scheduleRestart(1500);
}

inline void Portal::handleReset() {
    if (!authorized()) return;
    _storage.wipeNetwork();
    _storage.save();
    _rtc.s.failCount = 0;
    _rtc.s.lastStatus = SYNC_NONE;
    _rtc.s.channel = 0;
    _rtc.save();
    String msg = F("<h2>Reinitialise</h2><p>Connectez-vous au hotspot <b>");
    msg += htmlEscape(_storage.apSsid());
    msg += F("</b> pour configurer un nouveau Wi-Fi / serveur.</p>");
    sendPage(msg);
    scheduleRestart(1500);
}

inline void Portal::handleNotFound() {
    if (_ap) {
        // Captive portal: send every unknown URL to the setup page.
        _server.sendHeader(F("Location"), String("http://") + WiFi.softAPIP().toString() + "/", true);
        _server.send(302, F("text/plain"), "");
    } else {
        _server.send(404, F("text/plain"), F("Not found"));
    }
}

} // namespace ArduRoombaAuto

#endif
