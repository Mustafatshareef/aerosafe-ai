#!/bin/bash
# AeroSafe AI - Phase 1 acceptance test (simulation only).
# Starts PX4 SITL + Gazebo headless, runs the scripted flight N times,
# stops the simulator and prints a PASS/FAIL table. Logs: experiments/results/phase1/
# Usage: scripts/run_phase1_test.sh [runs=3]
RUNS=${1:-3}
PROJ="$(cd "$(dirname "$0")/.." && pwd)"
PX4_DIR=${PX4_DIR:-$HOME/PX4-Autopilot}
OUT="$PROJ/experiments/results/phase1"
mkdir -p "$OUT"
STAMP=$(date +%Y%m%d_%H%M%S)
PX4_LOG="$OUT/px4_sitl_$STAMP.log"

stop_sim () {
  pkill -f '^sleep infinity$' 2>/dev/null
  pkill -x px4 2>/dev/null
  pkill -f '^gz sim' 2>/dev/null
  pkill -f '^ruby .*gz sim' 2>/dev/null
  pkill -f '^[^ ]*mavsdk_server' 2>/dev/null
}

echo "== Phase 1 test: $RUNS run(s) =="
stop_sim; sleep 2

# PX4 must use the system Python -> start it in a clean env without the venv.
# stdin comes from 'sleep infinity': the pxh> shell then waits quietly. With no stdin
# (EOF) it prints "pxh>" in an endless loop and the log grows to many GB.
( unset VIRTUAL_ENV; export PATH=$(echo "$PATH" | tr ':' '\n' | grep -v "/.venv/" | paste -sd:); \
  cd "$PX4_DIR" && sleep infinity | HEADLESS=1 make px4_sitl gz_x500 > "$PX4_LOG" 2>&1 ) &

# Wait until PX4 has booted. We do NOT wait for "Ready for takeoff": PX4 only prints it
# once a ground station is connected, and the flight script itself is that GCS (MAVSDK
# sends GCS heartbeats). Position readiness is then checked by the flight script.
READY="Startup script returned successfully"
echo -n "Waiting for PX4 to boot"
for i in $(seq 1 180); do
  grep -q "$READY" "$PX4_LOG" 2>/dev/null && break
  # safety: never let the log grow past 50 MB
  if [ "$(stat -c %s "$PX4_LOG" 2>/dev/null || echo 0)" -gt 52428800 ]; then
    echo; echo "FAIL: PX4 log over 50 MB (shell loop?). Stopping."; stop_sim; exit 1
  fi
  echo -n "."; sleep 1
done
echo
if ! grep -q "$READY" "$PX4_LOG"; then
  echo "FAIL: PX4 SITL did not boot within 180 s. See $PX4_LOG"; stop_sim; exit 1
fi
echo "PX4 SITL booted. Waiting 5 s for sensors..."
sleep 5

source "$PROJ/.venv/bin/activate"
cd "$PROJ"
PASS=0
for r in $(seq 1 "$RUNS"); do
  echo; echo "---- run $r/$RUNS ----"
  if python -u control/phase1_flight.py; then PASS=$((PASS+1)); fi
  sleep 5
done
deactivate
stop_sim

echo; echo "== Phase 1 result: $PASS / $RUNS runs passed =="
echo "PX4 log: $PX4_LOG"
ls -1 "$OUT"/phase1_summary_*.json | tail -n "$RUNS"
[ "$PASS" -eq "$RUNS" ]
