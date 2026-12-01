#!/usr/bin/env bash
# Runs every check. Needs: node, g++.  (e2e needs Playwright, optional)
set -e
cd "$(dirname "$0")"
echo "== 1/5  ECU logic + closed-loop scenarios (JavaScript) =="
node tests/test_core.js | tail -3
echo "== 2/5  C++ ECU replays the same runs, outputs must match =="
g++ -std=c++11 -O2 -Wall -Wextra -DADAS_REAL=double -I ecu tests/test_ecu.cpp -o /tmp/adas_test_ecu
/tmp/adas_test_ecu tests/replay.csv
echo "== 3/5  Wokwi copy of the ECU header is identical =="
diff -q ecu/adas_logic.h wokwi/adas_logic.h && echo "identical"
echo "== 4/5  sketch.ino compiles on a PC (Arduino API stubs) =="
cp wokwi/sketch.ino /tmp/adas_sketch.cpp
g++ -std=c++17 -O1 -Wall -Wextra -Wno-unused-parameter -Itests/host -Iwokwi -x c++ /tmp/adas_sketch.cpp -x c++ tests/host/host_impl.cpp -o /tmp/adas_ecu_host
echo 'sketch builds; run  node tests/e2e_wokwi_host.js  for the full browser <-> firmware test'
echo "== 5/5  traffic, ACC, lane keeping, blind-spot checks =="
node tests/traffic_test.js | tail -4
