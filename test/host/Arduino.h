// Minimal Arduino.h stub so the pure-logic parts can be unit-tested on a PC.
#pragma once
#include <stdint.h>
#include <stddef.h>
#include <string.h>
typedef uint8_t byte;
inline unsigned long millis() { return 0; }
