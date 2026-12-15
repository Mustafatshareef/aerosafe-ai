# AeroSafe AI — notes for Claude Code

Reply to Mustafa in Arabic (Iraqi dialect is fine), including during technical steps.

## Project
AI-based emergency landing site detection for UAVs (M.Sc. project). Simulation only:
PX4 SITL + Gazebo Harmonic + MAVSDK-Python + YOLO. Never connect anything to a real UAV.
Master plan: phases 1-6 (see docs/PROGRESS_REPORT.md for the current state).

## Environment (Ubuntu native, not WSL2)
- PX4: ~/PX4-Autopilot (v1.18 beta), Gazebo Harmonic 8.16, laptop GPU RTX 4050.
- Project venv: ~/aerosafe-ai/.venv (Python 3.12; ultralytics, torch CUDA, mavsdk 3.17.4 - keep mavsdk<4).
- Gazebo Python bindings gz.transport13 / gz.msgs10 come from system packages;
  the venv has include-system-site-packages = true.

## Rules learned the hard way
- PX4 must be built/run WITHOUT the venv active (otherwise: "kconfiglib is not installed").
- Kill old PX4/Gazebo before a new run, or two drones overlap -> "Attitude failure (tilt)".
- NAV_DLL_ACT=0 is set for SITL (no ground station). Simulation only.
- Do not upgrade pip packages, firmware or system packages without asking.

## Existing demo (AI course, 2026-12-16) - do not break
- v1: perception/perception_node.py + control/supervisor_flight.py, scripts/run_demo.sh
- v2: perception/perception_node_v2.py + control/supervisor_v2.py, scripts/run_demo_v2.sh,
  scripts/spawn_playground.py, scripts/emergency.sh
New master-plan work goes in new files; do not edit the demo files unless asked.

## How to work
- Phase 1 acceptance test: scripts/run_phase1_test.sh 3 (logs in experiments/results/phase1/).
- Never claim a test passed without running it. Mark a phase COMPLETED only with evidence.
- Update docs/PROGRESS_REPORT.md after each milestone.
