#ifndef ARDUROOMBA_AUTONOMOUS_ROOMBALINK_H
#define ARDUROOMBA_AUTONOMOUS_ROOMBALINK_H

#include <Arduino.h>
#include "../ArduRoombaCore.h"
#include "../ArduRoombaCommands.h"
#include "Config.h"
#include "ServerConfig.h"

namespace ArduRoombaAuto {

/**
 * @file RoombaLink.h
 * @brief Programs the Roomba (clock + cleaning schedule) over the Open Interface
 *
 * Uses the hardware UART of the ESP-01 (GPIO1 = TX -> Roomba RXD,
 * GPIO3 = RX <- Roomba TXD) and GPIO2 as BRC. The robot is left in Passive
 * mode so it can fall asleep again by itself after 5 minutes.
 */

class RoombaLink {
public:
    RoombaLink();

    /// Wakes the robot (BRC) and enters Passive mode. Safe to call once per wake-up.
    bool begin();

    /// OI opcode 168. day: 0 = Sunday ... 6 = Saturday.
    bool setClock(uint8_t day, uint8_t hour, uint8_t minute);

    /// OI opcode 167 (15 data bytes). An empty schedule disables scheduled cleaning.
    bool setSchedule(const ArduRoomba::ScheduleData& schedule);

    /// Applies whatever the server config contains (clock and/or schedule).
    bool apply(const ServerConfig& cfg);

private:
    ArduRoomba::RoombaCore _core;
    ArduRoomba::RoombaCommands _commands;
    bool _ready;
};

using ArduRoomba::ErrorCode;

RoombaLink::RoombaLink()
    : _core(Serial, ROOMBA_BRC_PIN), _commands(_core), _ready(false) {}

inline bool RoombaLink::begin() {
    _ready = (_core.initializePassive(ROOMBA_BAUD, true) == ErrorCode::SUCCESS);
    return _ready;
}

inline bool RoombaLink::setClock(uint8_t day, uint8_t hour, uint8_t minute) {
    if (!_ready) return false;
    bool ok = (_commands.setDayTime(day, hour, minute) == ErrorCode::SUCCESS);
    delay(50);
    return ok;
}

inline bool RoombaLink::setSchedule(const ArduRoomba::ScheduleData& schedule) {
    if (!_ready) return false;
    bool ok = (_commands.setSchedule(schedule) == ErrorCode::SUCCESS);
    delay(50);
    return ok;
}

inline bool RoombaLink::apply(const ServerConfig& cfg) {
    bool ok = begin();
    if (!ok) return false;
    if (cfg.hasNow) {
        ok &= setClock(cfg.day, cfg.hour, cfg.minute);
    }
    if (cfg.hasSchedule) {
        ok &= setSchedule(cfg.schedule);
    }
    return ok;
}

} // namespace ArduRoombaAuto

#endif
