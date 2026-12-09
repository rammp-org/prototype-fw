#!/usr/bin/env bash
# Host test of EyouMotor::disable_together / enable_together (the chair's brakes all at once,
# 2026-12-08): the real eyou_motor.cpp against simulated DS402 drives on a simulated CAN bus
# (host/). No ESP-IDF or hardware. ~5 s.   ./run_host_test.sh
set -euo pipefail
cd "$(dirname "$0")"
out="$(mktemp -d)"
trap 'rm -rf "$out"' EXIT
"${CXX:-c++}" -std=c++20 -O1 -Wall -Wextra -Wno-unused-parameter -I host -I .. \
  -o "$out/group" group_brake_host_test.cpp ../eyou_motor.cpp -pthread
"$out/group"
