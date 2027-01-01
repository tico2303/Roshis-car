#!/bin/bash
# Test the IMU fault handling on this computer; no ESP32 needed. Takes about 45 seconds.
# Needs ArduinoJson, which "pio run -e main" downloads.
set -e
cd "$(dirname "$0")/../.."
out=$(mktemp -d)
trap 'rm -rf "$out"' EXIT
c++ -std=c++17 -Wall -pthread -DARDUINOJSON_ENABLE_ARDUINO_STRING=0 \
  -Itest/host/fakes -Ilib/io -Ilib/sensors/imu -I.pio/libdeps/main/ArduinoJson/src \
  test/host/imu_faults_test.cpp lib/io/i2c_bus.cpp -o "$out/test"
"$out/test"
