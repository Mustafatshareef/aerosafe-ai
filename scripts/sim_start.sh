#!/bin/bash
# AeroSafe AI - start PX4 SITL + Gazebo in the background (simulation only).
# Usage: scripts/sim_start.sh <log_file> [model=gz_x500_mono_cam_down] [world=default] [--gui]
#  - stops any old PX4 / gz sim / mavsdk_server first (two drones -> tilt failure)
#  - runs PX4 without the venv, stdin from 'sleep infinity' (else pxh> loops and the log explodes)
#  - starts a watchdog that stops the simulator if the log grows past 50 MB
#  - waits for "Startup script returned successfully" (max 180 s); exit 0 when booted
# Worlds in this repo's sim/worlds/ are found through GZ_SIM_RESOURCE_PATH / PX4_GZ_WORLD.
# Stop with scripts/sim_stop.sh.
LOG=$(realpath -m "${1:?usage: sim_start.sh <log_file> [model] [world] [--gui]}")
MODEL=${2:-gz_x500_mono_cam_down}
WORLD=${3:-default}
GUI=$4
PROJ="$(cd "$(dirname "$0")/.." && pwd)"
PX4_DIR=${PX4_DIR:-$HOME/PX4-Autopilot}
MAX_LOG=52428800

"$PROJ/scripts/sim_stop.sh" >/dev/null 2>&1
sleep 2
mkdir -p "$(dirname "$LOG")"
: > "$LOG"

HEADLESS_VAR="HEADLESS=1"; [ "$GUI" == "--gui" ] && HEADLESS_VAR=""
# Worlds and models from this repo (PX4's own folders are never modified).
export GZ_SIM_RESOURCE_PATH="$PROJ/sim/models:$PROJ/sim/worlds${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}"
if [ -f "$PROJ/sim/worlds/$WORLD.sdf" ]; then
  # PX4 looks up the world in its own worlds folder; a symlink is not allowed
  # (no changes in ~/PX4-Autopilot), so we start gz ourselves with our world first.
  EXT_WORLD="$PROJ/sim/worlds/$WORLD.sdf"
fi

if [ -n "$EXT_WORLD" ]; then
  # Start Gazebo with the repo world first. PX4's px4-rc.gzsim finds the running
  # world (via its /clock topic) and spawns the vehicle into it.
  # PX4's gz_env.sh (read only) gives the plugin path and server.config PX4 needs.
  GZ_ENV="$PX4_DIR/build/px4_sitl_default/gz_env.sh"
  [ -f "$GZ_ENV" ] || { echo "FAIL: $GZ_ENV missing (build PX4 once with make px4_sitl)"; exit 1; }
  ( . "$GZ_ENV"; gz sim --verbose=1 -r -s "$EXT_WORLD" >> "${LOG%.log}.gzsim.log" 2>&1 ) &
  if [ "$GUI" == "--gui" ]; then ( . "$GZ_ENV"; gz sim -g >> "${LOG%.log}.gzsim.log" 2>&1 ) & fi
  for i in $(seq 1 30); do gz topic -l 2>/dev/null | grep -q "^/world/.*/clock" && break; sleep 1; done
fi

( unset VIRTUAL_ENV; export PATH=$(echo "$PATH" | tr ':' '\n' | grep -v "/.venv/" | paste -sd:); \
  cd "$PX4_DIR" && sleep infinity | env $HEADLESS_VAR make px4_sitl "$MODEL" > "$LOG" 2>&1 ) &

# Watchdog: log-size guard (runs until px4 exits)
( sleep 20
  while pgrep -x px4 >/dev/null; do
    if [ "$(stat -c %s "$LOG" 2>/dev/null || echo 0)" -gt $MAX_LOG ]; then
      echo "WATCHDOG: log over 50 MB, stopping simulator" >> "$LOG.watchdog"
      "$PROJ/scripts/sim_stop.sh"; exit 1
    fi
    sleep 5
  done ) >/dev/null 2>&1 &

for i in $(seq 1 180); do
  grep -q "Startup script returned successfully" "$LOG" 2>/dev/null && { echo "PX4 booted ($MODEL, world=$WORLD) after ${i}s"; exit 0; }
  if [ "$(stat -c %s "$LOG")" -gt $MAX_LOG ]; then echo "FAIL: log over 50 MB"; "$PROJ/scripts/sim_stop.sh"; exit 1; fi
  sleep 1
done
echo "FAIL: PX4 did not boot within 180 s, see $LOG"
"$PROJ/scripts/sim_stop.sh"
exit 1
