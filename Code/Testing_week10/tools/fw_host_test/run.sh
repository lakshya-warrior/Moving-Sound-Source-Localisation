#!/bin/sh
# Week 10: syntax/type check of mic_node_wifi.ino against minimal ESP32 + Wi-Fi stub headers
# (both jumper variants).  This does NOT replace compiling for the ESP32 in the Arduino IDE.
set -e
cd "$(dirname "$0")"
CXX=${CXX:-clang++}
for J in 1 0; do
  sed "s/#define NODE_HAS_JUMPER 1/#define NODE_HAS_JUMPER $J/" ../../mic_node_wifi/mic_node_wifi.ino > /tmp/_mnw_$J.cpp
  $CXX -std=gnu++17 -fsyntax-only -Wall -Wextra -Wno-unused-parameter -Istubs_wifi -Istubs -I../../mic_node_wifi -x c++ /tmp/_mnw_$J.cpp
  echo "mic_node_wifi.ino syntax OK (NODE_HAS_JUMPER $J)"
done
