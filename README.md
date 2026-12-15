# AeroSafe AI

AI-based emergency landing site detection for UAVs.

When a simulated failure occurs (e.g. critical battery), the drone captures a
downward camera image, a YOLO model detects hazards (people, vehicles, trees,
buildings), and a planner selects the safest landing point farthest from all
hazards. The drone then lands there autonomously.

**Stack:** PX4 SITL · Gazebo · MAVSDK-Python · YOLO
**Status:** 🚧 Phase 1 — scripted flight (see `docs/PROGRESS_REPORT.md`)

## Project structure

| Folder | Purpose |
|---|---|
| `sim/` | Gazebo worlds and simulation config |
| `perception/` | YOLO hazard detection |
| `planning/` | Safe landing point selection |
| `control/` | Drone control via MAVSDK |
| `experiments/` | Results and metrics |
| `scripts/` | Run scripts |
| `docs/` | Notes, diagrams, figures |

## Roadmap

- [x] Phase 0 — Scope and repository setup
- [ ] Phase 1 — PX4 SITL + Gazebo (native Ubuntu), first scripted flight — *code ready, acceptance run pending*
- [ ] Phase 2 — Read the downward camera in Python
- [ ] Phase 3 — YOLO hazard detection
- [ ] Phase 4 — Safe landing point selection
- [ ] Phase 5 — Full pipeline: failure → search → autonomous landing
- [ ] Phase 6 — Evaluation, video and write-up

## Phase 1 — run the acceptance test

```bash
# PX4-Autopilot in ~/PX4-Autopilot, project venv in .venv (see docs/INITIAL_AUDIT.md)
scripts/run_phase1_test.sh 3        # 3 scripted flights, prints PASS x / 3
```
Logs: `experiments/results/phase1/`. Simulation only; never connect this to a real UAV.

## License

MIT
