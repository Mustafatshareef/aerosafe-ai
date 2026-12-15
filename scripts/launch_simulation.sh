#!/bin/bash
# AeroSafe AI - launch PX4 SITL + Gazebo (simulation only).
# Usage: scripts/launch_simulation.sh [model] [--headless]
#   model: gz_x500 (default) | gz_x500_depth | gz_x500_mono_cam_down
# Must run WITHOUT the project venv (PX4's build uses the system Python).
MODEL=${1:-gz_x500}
PX4_DIR=${PX4_DIR:-$HOME/PX4-Autopilot}
if [ -n "$VIRTUAL_ENV" ]; then
  echo "ERROR: a Python venv is active ($VIRTUAL_ENV). Run 'deactivate' first." >&2
  exit 1
fi
if [ ! -d "$PX4_DIR" ]; then
  echo "ERROR: PX4-Autopilot not found at $PX4_DIR (set PX4_DIR)." >&2
  exit 1
fi
[ "$2" == "--headless" ] && export HEADLESS=1
cd "$PX4_DIR" && exec make px4_sitl "$MODEL"
