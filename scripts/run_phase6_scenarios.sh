#!/bin/bash
# AeroSafe AI - Phase 6: run the scenario set end to end (PX4 SITL + Gazebo). Simulation only.
# Each scenario: start simulator with its world, run the state machine, stop simulator.
# Results: experiments/results/phase6/<scenario>_<stamp>_{summary.json,events.jsonl,*.jpg}
# Usage: scripts/run_phase6_scenarios.sh [scenario ...]   (default: S01..S14)
PROJ="$(cd "$(dirname "$0")/.." && pwd)"
if [ -n "$VIRTUAL_ENV" ]; then echo "Run without an active venv."; exit 1; fi
SCEN=("$@")
[ ${#SCEN[@]} -eq 0 ] && SCEN=(S01_empty S02_person S03_vehicle S04_trees S05_buildings \
  S06_multi_hazard S07_multi_region S08_no_valid S09_camera_failure S10_yolo_failure \
  S11_planner_failure S12_comm_interruption S13_emergency_in_flight S14_target_invalid)
trap '"$PROJ/scripts/sim_stop.sh"' EXIT
for s in "${SCEN[@]}"; do
  echo "===== $s ====="
  timeout 480 "$PROJ/.venv/bin/python" -u "$PROJ/scripts/run_full_pipeline.py" --scenario "$s" \
      --phase-dir phase6 2>&1 | grep -v -E 'FutureWarning|mavsdk-grpc|To carry on|To freeze|To migrate|from mavsdk import'
  "$PROJ/scripts/sim_stop.sh"; sleep 3
done
"$PROJ/.venv/bin/python" "$PROJ/scripts/phase6_evaluate.py"
