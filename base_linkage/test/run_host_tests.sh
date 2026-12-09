#!/usr/bin/env bash
# Build and run the base_linkage host-side tests (no ESP-IDF / hardware needed).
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

"$CXX" "${flags[@]}" -o "$out/geometry" geometry_host_test.cpp
"$out/geometry"
"$CXX" "${flags[@]}" -o "$out/drive" drive_host_test.cpp ../main/drive_controller.cpp
"$out/drive"
# preset-pose planner against the web console's own Go (pose_ref/, ~1 min)
"$CXX" "${flags[@]}" -O2 -o "$out/pose" pose_host_test.cpp
"$out/pose" pose_ref
# joystick HMI logic against the real rammp-rtps message structs (the submodule)
msgs_inc="${RAMMP_RTPS_MESSAGES:-../../external/rammp-rtps-main/components/rammp_rtps_messages/include}"
if [[ -f "$msgs_inc/messages.hpp" ]]; then
  "$CXX" "${flags[@]}" -I "$msgs_inc" -o "$out/joystick" joystick_host_test.cpp ../main/drive_controller.cpp ../main/pose_runner.cpp
  "$out/joystick"
else
  echo "SKIP joystick_host_test: no rammp-rtps messages at $msgs_inc (git submodule update --init external/rammp-rtps-main)"
fi
"$CXX" "${flags[@]}" -I "$stream_frame_inc" -o "$out/protocol" protocol_host_test.cpp
"$out/protocol"
# the simulated robot: real controller + module, simulated actuators (test/sim/), ~30 s
"$CXX" "${flags[@]}" -I sim -I "$stream_frame_inc" -o "$out/sim" sim_host_test.cpp ../main/base_controller.cpp ../main/base_module.cpp
"$out/sim" | grep -v '^  ok'
# preset poses on the simulated robot: hold, release part way, press again, refusals (~1 min)
"$CXX" "${flags[@]}" -O2 -I sim -o "$out/pose_sim" pose_sim_test.cpp ../main/pose_runner.cpp ../main/base_controller.cpp
"$out/pose_sim" | grep -v '^  ok'
# the chair wave: the stance against the firmware's own limits, and the runner's stages, pause,
# refusals, stops and Back to HOME on a fake base (~15 s)
"$CXX" "${flags[@]}" -O2 -o "$out/wave" wave_host_test.cpp -pthread
"$out/wave" | grep -v '^  ok'
