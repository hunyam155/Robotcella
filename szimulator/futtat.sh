#!/bin/sh
# A firmware forditasa PC-re a hardver-utanzattal, es a tesztek futtatasa:  sh futtat.sh
# (a futtathato fajl a rendszer ideiglenes mappajaba kerul)
cd "$(dirname "$0")"
OUT="${TMPDIR:-/tmp}/modbus_v12_sim"
cp ../esp32/robot_io_firmware/robot_io_firmware.ino sketch.cpp
g++ -std=gnu++17 -O1 -Wall -Wextra -Wno-unused-parameter -I. -include Arduino.h sketch.cpp sim.cpp -o "$OUT" && "$OUT"
