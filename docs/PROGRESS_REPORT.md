# AeroSafe AI — Progress Report

## Phase 0 — Scope and repository setup
**Status:** COMPLETED (before this report)
**Evidence:** GitHub commit `13d45c6`: README, licence and folder structure.

---

## Phase 1 — PX4 SITL + Gazebo, first scripted flight
**Status:** IN PROGRESS: code ready, waiting for the acceptance run on the laptop

**Implemented (2026-12-15):**
- `control/phase1_flight.py`: MAVSDK scripted flight with these steps: connect, health and position checks (global, local, home), arm with confirmation, takeoff to the target altitude, hover for a set time with the altitude band checked, land, touchdown confirmed by `in_air == False`, disarm confirmed by `armed == False`. Every step has a timeout. Each run writes a JSONL log and a JSON summary, and the exit code is 0 only if every step passed.
- `configs/flight.yaml`: connection, altitude, hover time, tolerance and timeouts.
- `scripts/launch_simulation.sh`: starts PX4 SITL + Gazebo (`gz_x500` by default, `--headless` option). Refuses to start if a venv is active.
- `scripts/run_phase1_test.sh`: acceptance test. Starts PX4 headless, waits for `Ready for takeoff`, runs the flight N times (default 3), stops the simulator and prints `PASS x / N`.
- `tests/test_phase1_logic.py` + `tests/fakes/mavsdk`: offline tests of the script's pass/fail decisions.
- `requirements.txt`.

**Files created or modified:**
`control/phase1_flight.py`, `configs/flight.yaml`, `scripts/launch_simulation.sh`, `scripts/run_phase1_test.sh`, `tests/test_phase1_logic.py`, `tests/fakes/mavsdk/__init__.py`, `requirements.txt`, `docs/INITIAL_AUDIT.md`, `docs/PROGRESS_REPORT.md`, `README.md`

**Tests executed:**
- `python tests/test_phase1_logic.py`, run by the assistant in its own environment against a **fake** MAVSDK:
  - `nominal`: exit 0 (PASS)
  - `arm_denied`: exit 1, fails at `arm` (PASS)
  - `never_lands`: exit 1, fails at `landing` (PASS)
  - `no_heartbeat`: exit 1, fails at `connect` (PASS)
- These only test the script's decisions. **They are not flight evidence.**

**Not yet executed (required for COMPLETED):**
- `scripts/run_phase1_test.sh 3` on the laptop against real PX4 SITL + Gazebo.

**Evidence available so far ([session], from earlier work today, not from this script):**
- PX4 SITL + Gazebo Harmonic launched many times.
- MAVSDK connected, armed, took off to 2.5 m, flew offboard and landed (screen recordings 14:29 and 15:11).

**Known issues:**
- The laptop was not connected to the assistant, so nothing was run there by the assistant.
- Today's demo code is not on GitHub yet.

**Remaining tasks:**
1. Copy the new files into `~/aerosafe-ai`.
2. Run `scripts/run_phase1_test.sh 3`.
3. Commit the logs from `experiments/results/phase1/` and push.
4. If 3/3 runs pass, mark Phase 1 COMPLETED with those logs as evidence.

**Next phase:** Phase 2, downward camera (`gz_x500_mono_cam_down`): acquisition, viewer, timestamps, saved frames.
