#!/bin/sh
# Host-side unit tests (no Arduino hardware needed).
# Needs g++ and the ArduinoJson (>= 7) sources: set ARDUINOJSON_DIR if not in the default place.
set -e
cd "$(dirname "$0")"
AJ="${ARDUINOJSON_DIR:-$HOME/Arduino/libraries/ArduinoJson/src}"
g++ -std=c++17 -Wall -Wextra -I. -I../../src -I"$AJ" \
    test_autonomous.cpp -o /tmp/test_autonomous
/tmp/test_autonomous
