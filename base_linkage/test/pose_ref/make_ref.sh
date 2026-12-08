#!/usr/bin/env bash
# Rebuild cases.txt + ref.txt: the web console's OWN planner code (../../web/src/app.js), cut out
# by line range into ref.mjs (no DOM, no three.js) and run under Node by gen.mjs (~5 min).
# Run after a change to the planner in app.js or to pose_planner.hpp, then run_host_tests.sh.
# The line ranges are app.js as of 2026-12-02 (d9c4b37): if app.js moved, fix them here
# (each range is named; node fails loudly if a cut lands mid-function).
set -euo pipefail
cd "$(dirname "$0")"
W=../../web/src
{
  echo "import {C3} from '$W/clear3d_data.js'; import fs from 'fs';"
  echo "const S = JSON.parse(fs.readFileSync('$W/assets/scene.json', 'utf8')); const G = S.geo;"
  sed -n 39,200p $W/app.js   # kinematics, clearance, checkSide, CORNERS / MIDS, REST
  sed -n 206,225p $W/app.js  # HOME (levelPose)
  sed -n 354,368p $W/app.js  # sideStatus, recoveryBounds
  sed -n 506,514p $W/app.js  # PATH_STEP, clonePose, lerpPose
  sed -n 557,566p $W/app.js  # midIK
  sed -n 699,703p $W/app.js  # presetPose
  sed -n 901,1049p $W/app.js # pathProblem, cornerGround, midRamp, rampPlan
  cat harness.mjs.part       # planGo: goTo's planning without the live run
} > ref.mjs
node gen.mjs
rm ref.mjs
