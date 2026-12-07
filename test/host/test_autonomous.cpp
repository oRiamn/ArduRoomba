// Host-side tests: OI encoding (opcode 167) and server JSON parsing.
// Build & run: test/host/run.sh
#include <stdio.h>
#include <string.h>
#include <ArduRoombaTypes.h>
#include "../../src/autonomous/ServerConfig.h"

using namespace ArduRoombaAuto;
static int failures = 0;
#define CHECK(cond) do { if (!(cond)) { printf("FAIL line %d: %s\n", __LINE__, #cond); failures++; } } while (0)

static bool parse(const char* json, ServerConfig& c) { return parseServerConfig(json, strlen(json), c); }

int main() {
    using ArduRoomba::ScheduleData;

    // --- Spec example: Wed 15:00 + Fri 10:36 => [40][0 0][0 0][0 0][15 0][0 0][10 36][0 0]
    {
        ScheduleData s;
        s.setDayTime(3, 15, 0); s.setDayEnabled(3, true);
        s.setDayTime(5, 10, 36); s.setDayEnabled(5, true);
        uint8_t b[15];
        s.encode(b);
        const uint8_t expected[15] = {40, 0,0, 0,0, 0,0, 15,0, 0,0, 10,36, 0,0};
        CHECK(memcmp(b, expected, 15) == 0);
    }
    // --- Disabled schedule => 15 zeros
    {
        ScheduleData s;
        uint8_t b[15]; memset(b, 0xAA, sizeof(b));
        s.encode(b);
        for (int i = 0; i < 15; i++) CHECK(b[i] == 0);
    }
    // --- A time stored on a disabled day must not leak into the frame
    {
        ScheduleData s;
        s.setDayTime(1, 9, 9);            // Monday time set, but day not enabled
        s.setDayTime(0, 7, 30); s.setDayEnabled(0, true);
        uint8_t b[15]; s.encode(b);
        CHECK(b[0] == 1 && b[1] == 7 && b[2] == 30 && b[3] == 0 && b[4] == 0);
    }

    // --- JSON: full document
    {
        ServerConfig c;
        CHECK(parse("{\"now\":{\"day\":3,\"hour\":14,\"minute\":22},"
                    "\"schedule\":{"
                    "\"sun\":{\"hour\":10,\"minute\":0,\"enabled\":false},"
                    "\"wed\":{\"hour\":15,\"minute\":0,\"enabled\":true},"
                    "\"fri\":{\"hour\":15,\"minute\":0,\"enabled\":true},"
                    "\"sat\":{\"hour\":10,\"minute\":30,\"enabled\":true}},\"version\":12}", c));
        CHECK(c.hasNow && c.day == 3 && c.hour == 14 && c.minute == 22);
        CHECK(c.hasSchedule && c.schedule.enabledDays == ((1 << 3) | (1 << 5) | (1 << 6)));
        CHECK(c.schedule.wedHour == 15 && c.schedule.friHour == 15 && c.schedule.satHour == 10 && c.schedule.satMinute == 30);
        CHECK(c.hasVersion && c.version == 12);
    }
    // --- JSON: empty schedule disables
    {
        ServerConfig c;
        CHECK(parse("{\"schedule\":{}}", c));
        CHECK(c.hasSchedule && c.schedule.enabledDays == 0 && !c.hasNow);
    }
    // --- robot name
    {
        CHECK(validDeviceName("salon"));
        CHECK(validDeviceName("Robot_1.up-stairs"));
        CHECK(validDeviceName("a"));
        CHECK(validDeviceName("12345678901234567890123456789012"));      // 32 characters
        CHECK(!validDeviceName("123456789012345678901234567890123"));    // 33 characters
        CHECK(!validDeviceName(""));
        CHECK(!validDeviceName("two words"));
        CHECK(!validDeviceName("a&b=c"));
        CHECK(!validDeviceName("caf\xc3\xa9"));
        CHECK(!validDeviceName(nullptr));
    }
    // --- reset payload: {"version": n, "reset": true}
    {
        ServerConfig c;
        CHECK(parse("{\"version\":1234,\"reset\":true}", c));
        CHECK(c.reset && c.hasVersion && c.version == 1234 && !c.hasNow && !c.hasSchedule);
    }
    // --- a normal configuration is not a reset
    {
        ServerConfig c;
        CHECK(parse("{\"version\":5,\"now\":{\"day\":1,\"hour\":1,\"minute\":1},\"schedule\":{}}", c));
        CHECK(!c.reset && c.hasNow && c.hasSchedule);
        CHECK(parse("{\"version\":5,\"reset\":false}", c));
        CHECK(!c.reset);
    }
    // --- JSON: missing schedule keeps stored one
    {
        ServerConfig c;
        CHECK(parse("{\"now\":{\"day\":\"sun\",\"hour\":0,\"minute\":5}}", c));
        CHECK(!c.hasSchedule && c.hasNow && c.day == 0 && c.minute == 5);
    }
    // --- JSON: a disabled day stays disabled (encoded as zeros)
    {
        ServerConfig c;
        CHECK(parse("{\"schedule\":{\"fri\":{\"hour\":8,\"minute\":15,\"enabled\":false}}}", c));
        CHECK(c.hasSchedule && c.schedule.enabledDays == 0);
        uint8_t b[15]; c.schedule.encode(b);
        for (int i = 0; i < 15; i++) CHECK(b[i] == 0);
    }
    // --- JSON: invalid inputs are rejected
    {
        ServerConfig c;
        CHECK(!parse("not json", c));
        CHECK(!parse("[]", c));
        CHECK(!parse("{\"now\":{\"day\":7,\"hour\":1,\"minute\":1}}", c));
        CHECK(!parse("{\"now\":{\"day\":1,\"hour\":24,\"minute\":1}}", c));
        CHECK(!parse("{\"schedule\":{\"xyz\":{\"hour\":10,\"minute\":0,\"enabled\":true}}}", c));
        CHECK(!parse("{\"schedule\":{\"mon\":{\"hour\":10,\"minute\":60,\"enabled\":true}}}", c));
        CHECK(!parse("{\"schedule\":{\"mon\":{\"hour\":10,\"minute\":0}}}", c));      // no "enabled"
        CHECK(!parse("{\"schedule\":[{\"day\":\"mon\",\"hour\":10,\"minute\":0,\"enabled\":true}]}", c)); // array: old format
        CHECK(!parse("{\"schedule\":[]}", c));
        CHECK(!parse("", c));
    }

    printf(failures ? "%d FAILURE(S)\n" : "ALL TESTS PASSED\n", failures);
    return failures ? 1 : 0;
}
