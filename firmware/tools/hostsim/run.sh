#!/bin/sh
# Builds the firmware sources for the PC with stand-in Arduino/M5/ESP headers and runs
#   test : calibration maths, input checks, Thing Description (written to /tmp/td.json)
#   sim  : the real action queue and motion code against a simulated arm on the serial link
# Needs g++ and ArduinoJson (taken from .pio/libdeps after one `pio run`, or set ARDUINOJSON=path/to/src).
set -e
cd "$(dirname "$0")/../.."
AJ=${ARDUINOJSON:-$(ls -d .pio/libdeps/*/ArduinoJson/src 2>/dev/null | head -1)}
[ -n "$AJ" ] || { echo "ArduinoJson not found: run 'pio run' once or set ARDUINOJSON"; exit 1; }
OUT=/tmp/hostsim; rm -rf $OUT; mkdir -p $OUT
FL="-std=gnu++17 -O0 -g -DARDUINO=10800 -DARDUINOJSON_ENABLE_ARDUINO_STRING=1 -DARDUINOJSON_ENABLE_PROGMEM=0
    -DARDUINOJSON_ENABLE_ARDUINO_STREAM=0 -DARDUINOJSON_ENABLE_ARDUINO_PRINT=0
    -Itools/hostsim/stubs -Iinclude -Isrc -I$AJ"
for f in src/*.cpp tools/hostsim/stubs_impl.cpp; do
  case $f in src/main.cpp) continue;; esac
  g++ $FL -c $f -o $OUT/$(basename $f .cpp).o
done
LIB=$(ls $OUT/*.o | grep -v /Thing.o)
g++ $FL tools/hostsim/test.cpp $LIB -o $OUT/test -lpthread
g++ $FL tools/hostsim/sim.cpp $OUT/*.o -o $OUT/sim -lpthread
$OUT/test
$OUT/sim
