/**
 * AutonomousRoomba - low-power, cloud-configured Roomba controller for ESP-01
 *
 * Flash this sketch, then connect to the Wi-Fi hotspot named
 * "<DEVICE_NAME>-setup" to enter your box Wi-Fi, your server address and an
 * admin password (and, if you want, another robot name).
 * After that the ESP sleeps 60 min / wakes 5 min, fetches the configuration of
 * its name from your server (the server in server/ handles several robots,
 * each with its own configuration) and programs the Roomba's clock and cleaning
 * schedule.
 *
 * Needs: board "Generic ESP8266 Module" (flash 1MB) and the ArduinoJson (>= 7)
 * library. Full documentation: docs/autonomous-mode.md. All the settings, with
 * their defaults, are listed in src/autonomous/Config.h.
 */

// Name of this robot on your server (letters, digits, . _ -). Each name has its
// own configuration there, so use a different one for every robot. It can also
// be changed afterwards in the setup page. The setup hotspot is named
// "<name>-setup", here "my-roomba-setup".
#define DEVICE_NAME "my-roomba"

// Sleep mode between two awake windows:
//   0 = light sleep, nothing to solder (default), a few mA, for a docked Roomba
//   1 = deep sleep, a few uA, needs GPIO16 wired to RST
#define DEEP_SLEEP 0
#define LIGHT_SLEEP_LISTEN_INTERVAL 8    // light sleep: wake for 1 Wi-Fi beacon out of 5 (max 10)

#define SLEEP_MIN 60   // minutes between two awake windows
#define AWAKE_MIN 5    // minutes awake: sync with the server + admin page

#include <ArduRoombaAutonomous.h>

void setup() {
    ArduRoombaAuto::run();  // never returns
}

void loop() {}
