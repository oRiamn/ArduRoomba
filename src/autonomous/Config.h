/**
 * @file config.h
 * @brief Compile-time settings of the AutonomousRoomba firmware (ESP-01).
 *
 * The only value you normally need to set before flashing is DEVICE_NAME: the
 * name of the robot on your server. The Wi-Fi hotspot the ESP creates so you
 * can configure the robot from your phone/computer is called
 * "<DEVICE_NAME>-setup". Every setting below can be overridden with a #define
 * in the sketch BEFORE including <ArduRoombaAutonomous.h>.
 */
#ifndef AUTONOMOUS_ROOMBA_CONFIG_H
#define AUTONOMOUS_ROOMBA_CONFIG_H

// ---------------------------------------------------------------------------
// Setup hotspot
// ---------------------------------------------------------------------------
// The hotspot is named "<robot name>-setup" (the name of the robot, see
// DEVICE_NAME below, cut to 26 characters; "roomba-setup" when it has no
// name). Define CONFIG_AP_SSID to force a fixed name instead.

// Hotspot password: empty string = open network, otherwise 8..63 characters.
#ifndef CONFIG_AP_PASSWORD
#define CONFIG_AP_PASSWORD ""
#endif

// Name of this robot on the server (1 to 32 characters among letters, digits,
// . _ -). Each name has its own configuration on the server, so give every
// robot a different one. It is only the initial value: it can be changed in the
// setup page. Empty = the ESP chip id is used.
#ifndef DEVICE_NAME
#define DEVICE_NAME ""
#endif

// How long the setup hotspot stays up when nobody configures the robot
// before the ESP goes back to sleep (it then retries after SLEEP_MIN).
#ifndef AP_WINDOW_MIN
#define AP_WINDOW_MIN 15
#endif

// ---------------------------------------------------------------------------
// Power cycle
// ---------------------------------------------------------------------------
// How the ESP waits between two awake windows:
//   0 = light sleep (default): no modification of the ESP-01 needed. The ESP
//       stays connected to the Wi-Fi and its CPU/radio nap between beacons,
//       about 3-15 mA on average. Fine when the Roomba sits on its dock.
//   1 = deep sleep: a few uA, but GPIO16 must be wired to RST (the ESP-01
//       does not expose GPIO16, so this needs a soldered wire; boards such as
//       the Wemos D1 mini only need a jumper between D0 and RST).
#ifndef DEEP_SLEEP
#define DEEP_SLEEP 0
#endif

// Light sleep only: the ESP wakes up for every Nth Wi-Fi beacon (DTIM).
// Higher = lower consumption but slower to answer on the network.
#ifndef LIGHT_SLEEP_LISTEN_INTERVAL
#define LIGHT_SLEEP_LISTEN_INTERVAL 3
#endif

#ifndef SLEEP_MIN
#define SLEEP_MIN 60            // time between two awake windows (minutes)
#endif

#ifndef AWAKE_MIN
#define AWAKE_MIN 5             // awake window (minutes): sync + admin page
#endif

// Consecutive failed syncs (Wi-Fi or server) before the setup hotspot is
// opened again, so a wrong password / address can be fixed.
#ifndef MAX_SYNC_FAILURES
#define MAX_SYNC_FAILURES 3
#endif

// ---------------------------------------------------------------------------
// Roomba link
// ---------------------------------------------------------------------------
#ifndef ROOMBA_BRC_PIN
#define ROOMBA_BRC_PIN 2        // ESP-01 GPIO2 -> Roomba BRC (see docs/esp01-wiring.png)
#endif

#ifndef ROOMBA_BAUD
#define ROOMBA_BAUD 19200       // forced by the 3 BRC pulses
#endif

// Waking the Roomba keeps its CPU on for 5 minutes, which costs far more
// energy than the ESP itself. The Roomba is therefore only contacted when
// the server config version changed, or every N wake-ups to refresh the
// clock (it also heals a clock lost after a battery change).
#ifndef ROOMBA_RESYNC_EVERY_WAKES
#define ROOMBA_RESYNC_EVERY_WAKES 24
#endif

// ---------------------------------------------------------------------------
// Cloud
// ---------------------------------------------------------------------------
#ifndef CLOUD_PATH
#define CLOUD_PATH "/config"
#endif
#ifndef CLOUD_TIMEOUT_MS
#define CLOUD_TIMEOUT_MS 8000
#endif

// Optional SHA-1 fingerprint (40 hex chars) of the server certificate.
// When empty, HTTPS is used WITHOUT certificate validation (encrypted but
// not authenticated).
#ifndef CLOUD_TLS_FINGERPRINT
#define CLOUD_TLS_FINGERPRINT ""
#endif

// ---------------------------------------------------------------------------
// Admin page (served on the LAN during the awake window)
// ---------------------------------------------------------------------------
#ifndef ADMIN_HOSTNAME
#define ADMIN_HOSTNAME "roomba"  // reachable as http://roomba.local/ (http://roomba-<name>.local/ once the robot has a name)
#endif

#endif // AUTONOMOUS_ROOMBA_CONFIG_H
