/**
 * @file ArduRoombaAutonomous.h
 * @brief Autonomous, low-power Roomba controller for ESP-01 / ESP8266
 *
 * Minimal sketch:
 * @code
 * #define DEVICE_NAME "salon"    // robot name; its setup hotspot is "salon-setup"
 * #include <ArduRoombaAutonomous.h>
 *
 * void setup() { ArduRoombaAuto::run(); }
 * void loop() {}
 * @endcode
 *
 * Header-only (nothing is compiled unless a sketch includes this file).
 * Requires the ArduinoJson (>= 7) library. All tunables are documented in
 * autonomous/Config.h and can be overridden with #define before the include.
 * See docs/autonomous-mode.md.
 */
#ifndef ARDUROOMBA_AUTONOMOUS_H
#define ARDUROOMBA_AUTONOMOUS_H

#if !defined(ESP8266)
#error "ArduRoombaAutonomous.h only supports the ESP8266 (ESP-01)."
#endif

#include "autonomous/Autonomous.h"

#endif
