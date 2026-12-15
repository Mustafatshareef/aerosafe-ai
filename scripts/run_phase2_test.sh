#!/bin/bash
# AeroSafe AI - Phase 2 acceptance test (downward camera). Simulation only.
# Starts PX4 SITL + Gazebo (gz_x500_mono_cam_down, world sim/worlds/aerosafe_field.sdf),
# runs scripts/phase2_camera_test.py, always stops the simulator at the end.
# Usage: scripts/run_phase2_test.sh [world=aerosafe_field]
WORLD=${1:-aerosafe_field}
PROJ="$(cd "$(dirname "$0")/.." && pwd)"
OUT="$PROJ/experiments/results/phase2"
mkdir -p "$OUT"
STAMP=$(date +%Y%m%d_%H%M%S)
if [ -n "$VIRTUAL_ENV" ]; then echo "Run without an active venv (PX4 needs system Python)."; exit 1; fi
trap '"$PROJ/scripts/sim_stop.sh"' EXIT
"$PROJ/scripts/sim_start.sh" "$OUT/px4_sitl_$STAMP.log" gz_x500_mono_cam_down "$WORLD" || exit 1
sleep 5
timeout 300 "$PROJ/.venv/bin/python" -u "$PROJ/scripts/phase2_camera_test.py" --world "$WORLD"
RC=$?
echo "PX4 log: $OUT/px4_sitl_$STAMP.log"
exit $RC
