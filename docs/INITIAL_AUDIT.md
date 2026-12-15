# AeroSafe AI — Initial Audit

**Date:** 2026-12-15
**Auditor:** Claude (AI coding assistant)

## How this audit was made

Each finding says where it comes from:

- **[repo]**: read directly from the GitHub repository `Mustafatshareef/aerosafe-ai` (commit `13d45c6`), cloned on 2026-12-15.
- **[session]**: seen in terminal output, screenshots or screen recordings that Mustafa shared on 2026-12-14/15. Not re-run by the auditor.
- **[not verified]**: could not be checked. The laptop was not connected to the assistant during this audit, so no command was run on it.

## 1. Repository (GitHub)

| Item | Finding | Source |
|---|---|---|
| Last commit | `13d45c6 Update README with structure and roadmap` | [repo] |
| Files | `README.md`, `LICENSE` (MIT), `.gitignore` (Python template) | [repo] |
| Folders | `sim/ perception/ planning/ control/ experiments/ scripts/ docs/`, each with only `.gitkeep` | [repo] |
| Source code | none | [repo] |
| README status | "Phase 0 — project setup"; roadmap says Phase 1 on WSL2 | [repo] |

**Conclusion:** on GitHub, Phase 0 (scope + skeleton) is the only completed phase.

## 2. Local work that is NOT on GitHub yet

Code written on 2026-12-15 for the AI-course demo exists only in `~/aerosafe-ai` on the laptop. The commits were not pushed, or the push did not succeed.

| File (local) | Purpose | Source |
|---|---|---|
| `perception/yolo_gz_camera.py` | YOLO on the Gazebo RGB camera | [session] |
| `perception/yolo_depth.py` | YOLO + depth-camera distance | [session] |
| `perception/perception_node.py` | perception → UDP (demo v1) | [session] |
| `control/supervisor_flight.py` | CRUISE / AVOID / HOVER supervisor (demo v1) | [session] |
| `control/fly_basic.py` | earlier test script, content unknown | [session] |
| `scripts/run_demo.sh`, `spawn_person.sh`, `move_person.sh`, `stop_demo.sh` | tmux launcher for demo v1 | [session] |
| v2 files (`perception_node_v2.py`, `supervisor_v2.py`, `spawn_playground.py`, `run_demo_v2.sh`, `emergency.sh`) | forward-camera emergency-landing demo | delivered, [not verified] on the laptop |
| `logs/run_*.jsonl` | supervisor decision logs | [session] |

These files are **forward-camera obstacle and demo work**. They are not the downward-camera pipeline that this plan describes, so they do not complete any phase from Phase 2 onwards. Phase 1 does not depend on them.

## 3. Machine and tools

| Item | Finding | Source |
|---|---|---|
| OS | Ubuntu (native dual boot with Windows), **not WSL2** as the plan says | [session] |
| Laptop / GPU | MSI Katana 15, NVIDIA RTX 4050; YOLO reported `cuda` | [session] |
| PX4 | `~/PX4-Autopilot`, `v1.18.0-beta1-2049-g7e761570db`; `px4_sitl` builds | [session] |
| Gazebo | Harmonic `8.16.0` | [session] |
| Gazebo Python bindings | `gz.transport13`, `gz.msgs10` import OK (system Python 3.12) | [session] |
| Project venv | `~/aerosafe-ai/.venv`, Python 3.12, `include-system-site-packages = true` | [session] |
| Python packages | `ultralytics` (YOLO11n), `torch` with CUDA, `mavsdk 3.17.4` | [session] |
| PX4 parameter | `NAV_DLL_ACT = 0`: no ground-station link required, **simulation only** | [session] |
| Models used | `gz_x500_depth` (forward RGB + depth) | [session] |
| Downward camera model | not used yet (`gz_x500_mono_cam_down` exists in PX4) | [not verified] |
| tmux | installed | [session] |

## 4. Known issues found so far

1. **Venv vs PX4 build.** With the venv active, `make px4_sitl` fails with `kconfiglib is not installed`. PX4 must run without the venv. The new launch scripts now check for this.
2. **Old simulator left running.** Starting a second simulation while an old Gazebo is still running puts two drones in one world. This causes `Attitude failure (tilt)` and arming is denied. The launch scripts now stop old processes first.
3. **Arming needs a ground station by default.** Solved with `NAV_DLL_ACT 0` for SITL. This must not be carried to real hardware.
4. **MAVSDK package rename.** `mavsdk` 3.x shows a `FutureWarning` that the package is now `mavsdk-grpc`. Pin to `mavsdk<4`.
5. **Unpushed work.** Today's code is only on the laptop.

## 5. Deviations from the master plan

- **Ubuntu native instead of WSL2.** This is better for Gazebo GPU rendering. The plan's WSL2 step is not needed.
- **Plan folders `planning/` and `configs/` are new.** The structure grows only as code is added, with no empty placeholder files.

## 6. What Phase 1 still needs (evidence, not new setup)

The setup items are reported working. What is missing is a **documented, repeatable scripted flight with logged evidence**:

- connect → health → arm → takeoff → hover → land → **landed and disarmed confirmed**;
- logs saved;
- repeated runs passing.

Added for that: `control/phase1_flight.py`, `configs/flight.yaml`, `scripts/launch_simulation.sh`, `scripts/run_phase1_test.sh`, and `tests/test_phase1_logic.py`.
