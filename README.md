# AeroSafe AI

AI-based emergency landing site detection for UAVs. **Simulation only** (PX4 SITL + Gazebo).
This is a research prototype, not ready for real UAVs. Never connect it to a real vehicle.

When a simulated failure occurs (e.g. critical battery), the drone captures a downward camera
image, a YOLO model detects hazards, and a planner selects a landing region away from the
detected hazards. The drone then flies there, re-checks the spot from above and lands.

**Stack:** PX4 SITL v1.18 beta · Gazebo Harmonic 8.16 · MAVSDK-Python 3.17 · Ultralytics YOLO11n
**Status:** see `docs/PROGRESS_REPORT.md` (per-phase evidence) and `experiments/metrics/metrics.md`.

## Roadmap
- [x] Phase 0: scope and repository setup
- [x] Phase 1: PX4 SITL + Gazebo (native Ubuntu), scripted flight. 3/3 PASS
- [x] Phase 2: downward camera in Python (acquisition, viewer, timestamps, failure checks). 8/8 PASS
- [ ] Phase 3: YOLO hazard detection. Pipeline works, but COCO YOLO11n misses most hazards from a nadir view and has no tree/building class. Fine-tuning pending
- [x] Phase 4: safe landing point selection (ground-plane projection, margins, score, failure reasons)
- [x] Phase 5: full pipeline in SITL (emergency → detect → plan → navigate → re-verify → land, 5 failure states). Integration done, **not safe yet** (limited by Phase 3)
- [ ] Phase 6: 24 scenario runs, metrics, demo video, draft report. 13/18 landings truly safe (simulator truth), 6/6 failure scenarios handled. Fine-tuning, repetitions and references pending

## Layout
| Folder | Purpose |
|---|---|
| `sim/` | worlds (`aerosafe_field.sdf`, generated `as_*.sdf` scenarios + ground truth) and models (`aerosafe_ground`) |
| `perception/camera/` | Gazebo camera subscriber, quality checks, viewer |
| `perception/detection/` | YOLO hazard detector + evaluation against ground truth |
| `planning/` | ground projection, candidates, hazard evaluation, score, selector |
| `control/` | MAVSDK client, emergency manager, emergency-landing state machine |
| `configs/` | `camera`, `perception`, `planner`, `emergency`, `flight` YAML |
| `experiments/` | `scenarios/scenarios.yaml`, `results/phaseN/`, `metrics/` |
| `scripts/` | simulator start/stop, phase tests, pipeline runner, evaluation |
| `tests/` | unit and offline integration tests (pytest) |
| `docs/` | plan, progress report, pipeline description, session summaries |

The AI-course demo (v1/v2) files in `perception/`, `control/` and `scripts/` are separate and
unchanged.

## Run (no venv active for the simulator scripts)
```bash
scripts/run_phase1_test.sh 3                     # scripted flight x3
scripts/run_phase2_test.sh                       # downward camera acceptance test
.venv/bin/python scripts/make_world.py           # (re)generate scenario worlds
.venv/bin/python scripts/phase3_detection_eval.py   # detection vs ground truth in SITL
.venv/bin/python scripts/phase4_planner_eval.py     # planner on saved real frames
.venv/bin/python scripts/run_full_pipeline.py --scenario S13_emergency_in_flight
scripts/run_phase6_scenarios.sh                  # all 14 scenarios + metrics
.venv/bin/python -m pytest tests -q              # offline tests
```
Manual simulator: `scripts/sim_start.sh <log> gz_x500_mono_cam_down <world> [--gui]`, then
`scripts/sim_stop.sh`.

## License
MIT
