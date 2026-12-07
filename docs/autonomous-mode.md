# Autonomous mode (ESP-01)

Low-power firmware that makes a Roomba autonomous: the ESP-01 sleeps (light sleep by default, deep sleep optionally) for 60 minutes, wakes for 5, fetches its configuration from **your** server, remembers it, and programs the Roomba's clock and weekly cleaning schedule through the iRobot Open Interface.

## How it works

```
sleep 60 min -> wake 5 min -> sleep ...
                       |
                       |-- connect to your Wi-Fi (light sleep: already connected; deep sleep: channel/BSSID cached in RTC memory)
                       |-- GET http(s)://<server>:<port>/config?id=<robot name>&v=<version>
                       |-- keep the config in flash (only written when it changes)
                       |-- Roomba: wake (BRC) -> START (Passive) -> 168 set clock -> 167 set schedule
                       '-- admin page on the LAN until the 5 minutes are over
```

The Roomba runs the cleaning on its own clock, so the ESP does not need to be awake at cleaning time.

### OI commands used (iRobot Open Interface spec, `docs/irobot-*-oi-spec.pdf`)

| Opcode | Name | Frame |
|---|---|---|
| 128 | Start | `[128]` (Passive mode, the only mode where the Roomba can sleep) |
| 168 | Set Day/Time | `[168][day 0=Sun..6=Sat][hour][minute]` |
| 167 | Schedule | `[167][days bitmask, bit0=Sun][Sun h][Sun m] ... [Sat h][Sat m]` (15 data bytes) |

Both commands are ignored by the robot if its Clock or Schedule button is pressed at that moment. The Roomba is only reprogrammed when the server `version` or the schedule changed, or every `ROOMBA_RESYNC_EVERY_WAKES` wake-ups (default 24, i.e. about daily), because keeping the robot awake costs far more energy than the ESP.

## First setup

1. Open `examples/AutonomousRoomba` (a single `.ino`), set `DEVICE_NAME` (and optionally `CONFIG_AP_PASSWORD`), select **Generic ESP8266 Module**, flash size **1MB**, flash it. Install **ArduinoJson >= 7**. The minimal sketch is:

   ```cpp
   #define DEVICE_NAME "salon"     // name of the robot; its setup hotspot is "salon-setup"
   #include <ArduRoombaAutonomous.h>

   void setup() { ArduRoombaAuto::run(); }
   void loop() {}
   ```

   The code lives in the library (`src/autonomous/`, header-only: nothing is compiled unless a sketch includes `ArduRoombaAutonomous.h`). Every tunable (`SLEEP_MIN`, `AWAKE_MIN`, `ROOMBA_BRC_PIN`, `CLOUD_TLS_FINGERPRINT`...) is documented in `src/autonomous/Config.h` and can be overridden with a `#define` before the include.
2. Connect to the hotspot named `<DEVICE_NAME>-setup` (here `salon-setup`; `roomba-setup` when the robot has no name; `CONFIG_AP_SSID` forces a fixed name instead), a page opens (or browse to `http://192.168.4.1`).
3. Enter: a **name for the robot** (optional), your box Wi-Fi SSID + password, the server domain/IP (+ port, HTTPS or not) and an **admin password**.

   The name (1 to 32 characters: letters, digits, `.` `_` `-`) is the identity of the robot on the server: each name has its own configuration, so several robots can use the same server. Without a name the ESP chip id is used. The name also gives the admin page its address, `http://roomba-<name>.local/`, so several robots do not clash on the same network.
4. The ESP reboots, connects and starts its cycle.

If nobody configures the robot, the hotspot closes after `AP_WINDOW_MIN` minutes and comes back after the next sleep.

## Changing the configuration later

During each 5-minute awake window the ESP serves `http://roomba.local/` (or its IP) on your LAN, protected by HTTP Basic auth (user `admin`, your admin password). You can change Wi-Fi/server/password there and see the sync status.

**Reset** (to change Wi-Fi or server):
- from the admin page: *Reinitialiser la connexion*, or
- from the server: the same `/config` endpoint answers `{"version": n, "reset": true}` instead of the configuration. The ESP then calls `/config?id=...&reset_ack=1` so the server stops asking, erases the Wi-Fi + server settings and reopens the setup hotspot. The `reset` key is never present in a normal configuration answer.

The admin password survives a reset and is required on the setup hotspot, so a neighbour cannot take over the robot. It can only be cleared by re-flashing.

If the **first** connection that follows the setup page fails (bad Wi-Fi password, 5 GHz network, wrong server address...), the setup hotspot reopens **immediately** for `AP_WINDOW_MIN` minutes, so the mistake can be corrected without waiting. Later on, the hotspot reopens by itself after `MAX_SYNC_FAILURES` (3) failed syncs in a row (box or server down for hours...); a single failed sync only makes the ESP retry at its next wake-up.

## Server API

`GET /config?id=<robot name>&v=<last known version>` (`id` is the name set on the robot, or its chip id) returns either the configuration:

```json
{
  "version":  12,
  "now":      {"day": 3, "hour": 14, "minute": 22},
  "schedule": {
    "sun": {"hour": 0,  "minute": 0,  "enabled": false},
    "mon": {"hour": 0,  "minute": 0,  "enabled": false},
    "tue": {"hour": 0,  "minute": 0,  "enabled": false},
    "wed": {"hour": 15, "minute": 0,  "enabled": true},
    "thu": {"hour": 0,  "minute": 0,  "enabled": false},
    "fri": {"hour": 15, "minute": 0,  "enabled": true},
    "sat": {"hour": 10, "minute": 30, "enabled": true}
  }
}
```

or, when the robot must forget its Wi-Fi/server settings (`reset` only ever appears with the value `true`):

```json
{ "version": 12, "reset": true }
```

- `now`: the **local** time (the server handles time zone and DST). `day` is `0..6` (0 = Sunday) or `"sun".."sat"`.
- `schedule`: one key per weekday (`"sun".."sat"`), each with `hour`, `minute` and `enabled` (all mandatory; a disabled day is sent to the Roomba as zeros; the reference server keeps the time you set on a disabled day so that enabling it again restores it, but sends 00:00 to the robot). Days that are not listed are disabled, `{}` disables scheduled cleaning, and omitting `schedule` keeps the stored one. The Roomba supports one start time per weekday.
- `version`: any number that **changes whenever the configuration changes** (the robot reprograms the Roomba when it differs from the one it has). The reference server uses a checksum of the time zone and schedule, so a robot is only reprogrammed when its own configuration really changes.

A ready-to-run server is in `server/`: **Node.js + Express** for the API and the robots, and a small **React** web interface (built with Vite and served by Express). Node >= 22.2 is required.

```
cd server
npm install
npm run build        # installs and builds the React interface (server/web -> server/web/dist)
ROOMBA_PORT=8080 ROOMBA_TZ=Europe/Paris ROOMBA_SCHEDULE="wed,fri@15:00;sat@10:30" npm start
```

For development, `npm run dev` runs the API with auto-reload and `npm --prefix web run dev` serves the interface on `:5173` (proxying `/api` to `:8080`). `npm test` runs the server tests.

**Several robots**: every robot is identified by its name. A robot seen for the first time is added to the list automatically and follows the **default configuration** until you give it **its own** one; it can go back to the default at any time.

Open `http://localhost:8080/` (no authentication by default) to:
- see the robots (last seen, default or own configuration, whether they have the latest version),
- edit the **default** configuration (weekly cleaning schedule, one start time per weekday in 15-minute steps, and time zone), or click *Edit* on a robot to edit **its own** configuration,
- watch the robots live: the page is updated by the server over a WebSocket (`/ws`, no polling), and a robot shows *pulling its configuration…* while it fetches it,
- ask a robot to **reset** its Wi-Fi/server settings (or cancel the request), or remove it from the list.

Settings (environment variables): `ROOMBA_PORT` (8080), `ROOMBA_HOST` (0.0.0.0), `ROOMBA_DATA_FILE` (`roomba_state.json`; `/data/state.json` in Docker), optional `ROOMBA_ADMIN_TOKEN`, and `ROOMBA_TZ` / `ROOMBA_SCHEDULE` which only seed the default configuration at the very first start (afterwards the configurations live in the data file and are edited from the web interface).

The same operations are available over HTTP (JSON; a schedule uses the same per-day format as the robot payload; `timezone` and `schedule` are both optional in a `PUT`, an omitted one keeps its current value):

```
GET    /api/default                       default configuration
PUT    /api/default                       {"timezone":"Europe/Paris","schedule":{"mon":{"hour":8,"minute":30,"enabled":true}}}
GET    /api/robots                        all robots (last seen, version, own/default, reset pending...)
GET    /api/robots/salon                  one robot
PUT    /api/robots/salon/config           give "salon" its OWN configuration (same body as /api/default)
DELETE /api/robots/salon/config           "salon" follows the default again
GET    /api/robots/salon/payload          what "salon" would receive from /config right now
POST   /api/robots/salon/reset            ask it to forget its Wi-Fi/server settings
DELETE /api/robots/salon/reset            cancel that request
DELETE /api/robots/salon                  remove it
GET    /api/timezones                     time zones offered in the interface
WS     /ws                                live updates (read-only): {type:"snapshot",default,robots} after every change,
                                          {type:"pull",name,phase:"start"|"end",outcome} when a robot calls /config
```

Authentication is **disabled by default**: anyone who can reach the port can edit the schedule, so keep the server on a trusted network for now. To enable it later, set `ROOMBA_ADMIN_TOKEN`: the web interface then asks for any user + that password, and the API accepts `Authorization: Bearer <token>`. `GET /config` (used by the robot) is never authenticated: it only exposes the schedule and the local time.

Docker image (the configuration is kept in the `/data` volume):

```
cd server
docker build -t arduroomba-config-server .
docker run -d --name roomba-config -p 8080:8080 -v roomba-data:/data \
  -e ROOMBA_TZ=Europe/Paris arduroomba-config-server
# or: docker compose up -d   (edit server/docker-compose.yml first)
```

The server speaks plain HTTP; put it behind a reverse proxy (Caddy, Traefik, nginx...) for HTTPS, especially once you enable the admin password, which otherwise travels in clear text.

HTTPS is used without certificate validation unless you set `CLOUD_TLS_FINGERPRINT` (SHA-1 fingerprint of your certificate).

## Hardware

Base wiring: `docs/esp01-wiring.png` (Roomba TXD -> ESP RX via the transistor, ESP TX -> Roomba RXD, GPIO2 -> BRC, GND, Vpwr -> buck converter -> 3.3 V).

**Sleep mode** (`DEEP_SLEEP` in `src/autonomous/Config.h`, set before including the library):

| | Light sleep (`DEEP_SLEEP 0`, default) | Deep sleep (`DEEP_SLEEP 1`) |
|---|---|---|
| Hardware change | none | GPIO16 wired to RST |
| ESP consumption while waiting | about 3-15 mA (`LIGHT_SLEEP_LISTEN_INTERVAL`, default 3, lowers it) | a few uA |
| Wi-Fi | stays associated, no reconnection | reconnects at each wake-up |
| Suited to | a Roomba that sits on its dock and recharges | a battery that is not being recharged |

Light sleep keeps the ESP powered all the time, so over a day it uses a few hundred mAh: it is only appropriate while the Roomba is docked and charging.

**Deep sleep only:** the ESP8266 wakes itself by pulling its **GPIO16 low to RST**. The ESP-01 does not expose GPIO16, so a thin wire must be soldered from the GPIO16 pin of the ESP8266 chip to the RST pad of the module. Without it the ESP never wakes up after the first sleep. Boards that expose both pins (Wemos D1 mini, NodeMCU: `D0` -> `RST`) only need a jumper wire.

```
ESP8266 chip GPIO16 ----- wire ----- ESP-01 RST pin
```

Notes:
- The UART of the ESP-01 is shared with the Roomba, so there is no serial debug output; use the admin page status block.
- At every boot the ESP ROM prints a log at 74880 baud on TX (the line going to the Roomba RXD). The Roomba sees it as framing noise; check on your robot that it does not disturb it (a series resistor / disconnecting TX during reset are the usual workarounds).
- The Roomba wakes up from a BRC pulse; on some firmware versions this does not work while the robot sits on its dock (see the OI spec, "Dock wakeup").
- Size: about 430 KB of the 1 MB flash, 31 KB of RAM.

## Tests

`test/host/run.sh` (needs g++ and ArduinoJson sources) checks the opcode 167 encoding (including the spec example, Wed 15:00 + Fri 10:36 -> days byte 40) and the JSON parser on a PC.
