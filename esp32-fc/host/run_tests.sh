#!/bin/sh
# Alle PC-Tests: Unit-Tests, Closed-Loop-Simulation, Compile-Check der ESP32-Dateien gegen API-Mocks
set -e
cd "$(dirname "$0")"
CXX=${CXX:-g++}
echo "== Unit-Tests =="
$CXX -std=c++17 -O2 -I../src -Wall -Wextra -Werror -o test_core test_core.cpp ../src/core/*.cpp
./test_core
echo "== Simulation =="
$CXX -std=c++17 -O2 -I../src -Wall -Wextra -o sim sim.cpp ../src/core/*.cpp
./sim log.csv
echo "== Compile-Check ESP32-Code (Mocks) =="
for f in ../src/main.cpp ../src/hal/mpu6050.cpp ../src/hal/dshot.cpp; do
  $CXX -std=gnu++17 -Wall -Wextra -Werror -Wno-unused-parameter -Imock -I../src -c "$f" -o /tmp/fc_check.o
done
echo "OK"
if command -v python3 >/dev/null && python3 -c "import matplotlib" 2>/dev/null; then python3 plot.py log.csv sim_result.png; fi
