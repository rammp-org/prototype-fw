#!/usr/bin/env bash
# Build and run the STEM host-side tests (no ESP-IDF / hardware needed).
#
#   ./run_host_tests.sh                 # uses ../managed_components/espp__stream_frame (after an idf.py build)
#   ./run_host_tests.sh ~/esp-cpp/espp  # or point at an espp checkout for the stream_frame header
set -euo pipefail
cd "$(dirname "$0")"

if [[ $# -ge 1 ]]; then
  stream_frame_inc="$1/components/stream_frame/include"
else
  stream_frame_inc="../managed_components/espp__stream_frame/include"
fi
if [[ ! -f "$stream_frame_inc/stream_frame.hpp" ]]; then
  echo "stream_frame.hpp not found at $stream_frame_inc (run 'idf.py build' once, or pass an espp checkout)" >&2
  exit 1
fi

out="$(mktemp -d)"
trap 'rm -rf "$out"' EXIT
CXX="${CXX:-c++}"
flags=(-std=c++20 -Wall -Wextra -I ../main)

"$CXX" "${flags[@]}" -o "$out/kinematics" kinematics_host_test.cpp ../main/ik_5bar.cpp
"$out/kinematics"
"$CXX" "${flags[@]}" -I "$stream_frame_inc" -o "$out/protocol" protocol_host_test.cpp
"$out/protocol"
"$CXX" "${flags[@]}" -o "$out/operable_range" operable_range_host_test.cpp
"$out/operable_range"
"$CXX" "${flags[@]}" -o "$out/level_trajectory" level_trajectory_host_test.cpp ../main/ik_5bar.cpp
"$out/level_trajectory"
# seat swivel: conversions + SeatSwivel against a simulated MyActuator (V2 and V3);
# stubs/ stands in for espp's logger / NVS and the CAN adapter
"$CXX" "${flags[@]}" -I stubs -o "$out/swivel" swivel_host_test.cpp ../main/seat_swivel.cpp
"$out/swivel"
# seat joystick: rate jog of the 5-bar from the RTPS seat stick (deadband, dead man,
# gating, edge hold, pause when another source moves the seat)
"$CXX" "${flags[@]}" -o "$out/seat_joystick" seat_joystick_host_test.cpp
"$out/seat_joystick"
# seat pose-move streaming: StemController + PairedEyouActuator on six simulated drives
# (sim_motor/), real time, ~1 min: smoothness against the Nov baseline on the chair's uneven
# ticks, every move settles, the velocity-streaming gates (timing based: run on an idle PC)
"$CXX" "${flags[@]}" -I sim_motor -I stubs -I ../../components/paired_eyou_actuator -o "$out/seat_motion" \
  seat_motion_host_test.cpp ../main/stem_controller.cpp ../main/ik_5bar.cpp \
  ../../components/paired_eyou_actuator/paired_eyou_actuator.cpp -pthread
"$out/seat_motion"
