# AeroSafe AI — Progress Report

## Phase 0 — Scope and repository setup
**Status:** COMPLETED (before this report)
**Evidence:** GitHub commit `13d45c6`: README, licence and folder structure.

---

## Phase 1 — PX4 SITL + Gazebo, first scripted flight
**Status:** COMPLETED (2026-12-15, evidence verified by the assistant in the autonomous session)

**Implemented:**
- `control/phase1_flight.py`: MAVSDK scripted flight with these steps: connect, health and position checks (global, local, home), arm with confirmation, takeoff to the target altitude, hover for a set time with the altitude band checked, land, touchdown confirmed by `in_air == False`, disarm confirmed by `armed == False`. Every step has a timeout. Each run writes a JSONL log and a JSON summary, and the exit code is 0 only if every step passed.
- `configs/flight.yaml`: connection, altitude (2.5 m), hover time (10 s), tolerance (0.5 m) and timeouts.
- `scripts/launch_simulation.sh`: starts PX4 SITL + Gazebo (`gz_x500` by default, `--headless` option). Refuses to start if a venv is active.
- `scripts/run_phase1_test.sh`: acceptance test. Starts PX4 headless with stdin from `sleep infinity` and a 50 MB log guard, waits for `Startup script returned successfully`, runs the flight N times (default 3), stops the simulator and prints `PASS x / N`.
- `tests/test_phase1_logic.py` + `tests/fakes/mavsdk`: offline tests of the script's pass/fail decisions (fake MAVSDK, **not flight evidence**).

**Tests executed:**
- `scripts/run_phase1_test.sh 3`, run by Mustafa on the laptop on 2026-12-15 at 15:56-15:58 against real PX4 SITL (v1.18 beta) + Gazebo Harmonic 8.16, model `gz_x500`, headless.
- Offline logic tests: `python tests/test_phase1_logic.py` (fake MAVSDK).

**Test results: PASS 3 / 3**

| Run | Result | Duration | Takeoff (reached) | Hover altitude band (10 s) | Touchdown |
|---|---|---|---|---|---|
| 155652 | PASS | 26.74 s | 2.01 m in 6.2 s | 2.01-2.49 m | 5.8 s |
| 155723 | PASS | 26.87 s | 2.00 m in 6.3 s | 2.00-2.48 m | 5.6 s |
| 155755 | PASS | 26.88 s | 2.01 m in 6.2 s | 2.01-2.50 m | 5.8 s |

All 7 steps (connect, health_check, arm, takeoff, hover, landing, disarm) passed in each run.

**Evidence (verified by reading the files, not re-run):**
- `experiments/results/phase1/phase1_summary_20261215_155652.json`, `_155723.json`, `_155755.json` (all `"result": "PASS"`).
- `experiments/results/phase1/phase1_flight_20261215_155652.jsonl`, `_155723.jsonl`, `_155755.jsonl` (telemetry logs).
- `experiments/results/phase1/px4_sitl_20261215_155629.log` (67 KB, git-ignored as `*.log`). The PX4 side confirms the runs independently: one `Ready for takeoff!`, then exactly three cycles of `Armed by external command` → `Takeoff detected` → `Landing at current position` → `Landing detected` → `Disarmed by landing`, then `PX4 Exiting`. No tilt, failsafe or error messages. An extract is committed as `experiments/results/phase1/px4_events_20261215_155629.txt`.

**Notes on the evidence:**
1. **Failed attempt at 15:51 is NOT part of the evidence.** `px4_sitl_20261215_155145.log` shows a PX4 build and boot (`Startup script returned successfully`) and `No connection to the GCS` warnings, but no `Ready for takeoff`, no arming and no flight summary. It was the attempt before the final fix of the test script. It is kept as a record of a failed attempt only.
2. **Before that, at 15:33, a run hung** because PX4 was started in the background without stdin: the `pxh>` shell looped and the log grew to about 13 GB. Fixed in `run_phase1_test.sh` by feeding stdin from `sleep infinity` and adding a 50 MB log-size guard.
3. **`Preflight Fail: No connection to the GCS`** appears at the start of every boot (3 times in the passing log). It is expected: PX4 has no GCS until the MAVSDK script connects (MAVSDK sends GCS heartbeats). It did not block `Ready for takeoff` or arming once the script connected.
4. **Definition of "takeoff reached":** the script counts the takeoff as reached when the relative altitude is ≥ target − tolerance, i.e. 2.5 − 0.5 = **2.0 m**. That is why the summaries say "reached 2.00/2.01 m". During the 10 s hover the altitude stayed within the required band 2.5 ± 0.5 m in all runs (2.00-2.50 m).

**Accepted deviation from the master plan:** the plan says WSL2 + Ubuntu. The machine runs **native Ubuntu** (dual boot). This is accepted: it is better for Gazebo GPU rendering, and the PX4/Gazebo/MAVSDK stack is the same.

**Known issues:**
- No video/screenshot from the acceptance run itself (it ran headless). Earlier screen recordings (14:29, 15:11) show manual flights with GUI, not this script.
- `docs/installation.md` is not written yet; versions are listed in `docs/INITIAL_AUDIT.md` §3.

**Next phase:** Phase 2, downward camera (`gz_x500_mono_cam_down`).
