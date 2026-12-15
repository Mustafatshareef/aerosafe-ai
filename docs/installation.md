# Installation (simulation only)

Measured on the development laptop on 2026-12-15:

| Item | Version |
|---|---|
| OS | Ubuntu 24.04.5 LTS, native (the master plan says WSL2; native Ubuntu is an accepted deviation) |
| GPU | NVIDIA GeForce RTX 4050 Laptop, 6 GB, driver 620.73.04 |
| PX4-Autopilot | `v1.18.0-beta1-2049-g7e761570db` in `~/PX4-Autopilot` (unmodified) |
| Gazebo | Harmonic, `gz sim` 8.16.0 |
| Python | 3.12.3, venv `~/aerosafe-ai/.venv` with `include-system-site-packages = true` |
| Gazebo Python bindings | `gz.transport13`, `gz.msgs10` (Ubuntu packages, seen by the venv) |
| Python packages | mavsdk 3.17.4 (keep `<4`), ultralytics 8.4.239, torch 2.15.0 (CUDA), numpy 2.5.5, PyYAML 6.0.1, psutil 7.2.2, pytest 9.2.0 |
| YOLO weights | `yolo11n.pt` in the repo root (not committed) |
| Gazebo Fuel models (cache `~/.gz/fuel`) | Standing person, Walking person, Male visitor, Casual female, Oak tree, Pine tree, FoodCourtBenchLong, SUV, Pickup, Prius Hybrid, Hatchback blue |

## Steps
1. PX4: clone PX4-Autopilot, run `Tools/setup/ubuntu.sh`, then `make px4_sitl gz_x500` once
   (**without** the project venv active, otherwise you get `kconfiglib is not installed`).
2. Gazebo Harmonic + Python bindings: `python3-gz-transport13`, `python3-gz-msgs10`.
3. Project venv: `python3 -m venv --system-site-packages .venv && .venv/bin/pip install -r requirements.txt`.
4. Fuel models (one time, about 60 MB): the worlds reference them by URL, and Gazebo downloads
   them on first load. To fetch them ahead of time, use
   `gz fuel download -u "https://fuel.gazebosim.org/1.0/OpenRobotics/models/<name>"`.
5. PX4 parameter for SITL without a ground station: `NAV_DLL_ACT = 0`. **Simulation only.**
6. Check: `scripts/run_phase1_test.sh 3` → `PASS 3 / 3`.

## Rules
- Stop old simulators before starting a new one (`scripts/sim_stop.sh`). Two vehicles cause
  `Attitude failure (tilt)`.
- PX4 in the background needs stdin (`sleep infinity | make ...`), otherwise the `pxh>` prompt
  loops and fills the log. `scripts/sim_start.sh` does this and has a 50 MB log guard.
- Never point any of this at a real vehicle.
