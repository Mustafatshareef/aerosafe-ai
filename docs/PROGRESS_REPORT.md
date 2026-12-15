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

---

## Phase 2 — Downward camera integration
**Status:** COMPLETED (2026-12-15, autonomous session, real PX4 SITL + Gazebo)

**Implemented:**
- `perception/camera/frame.py`: `Frame` (BGR image, sim time, host receive time, seq), `decode_image` (8-bit RGB/BGR/RGBA/BGRA/L with size, step and format checks → `FrameFormatError`), `frame_quality` (brightness, contrast, Laplacian sharpness → `ok` + reasons).
- `perception/camera/gz_camera.py`: `GzCamera` gz-transport subscriber (image + camera_info), thread-safe latest frame, FPS, max gap, decode-error counter, status `NO_DATA / OK / STALE` (stale after 1 s), `latest(max_age_s)` never returns an old frame.
- `perception/camera/viewer.py` + `scripts/run_camera_viewer.py`: real-time viewer (window or `--headless`) showing status, resolution, FPS, sim timestamp, frame age, decode errors.
- `configs/camera.yaml`: topics, stale timeout, quality thresholds.
- `sim/worlds/aerosafe_field.sdf`: test field (grass, paved pad at home, road, sand pad, 3 people, 2 trees, bench; Fuel models from the local cache). Physics and geo origin same as PX4 `default.sdf`.
- `scripts/sim_start.sh` / `scripts/sim_stop.sh`: reusable simulator start/stop (no venv, `sleep infinity` stdin, 50 MB log watchdog, repo worlds via a pre-started `gz sim` with PX4's `gz_env.sh`, nothing changed in `~/PX4-Autopilot`).
- `control/mavsdk_client.py`: shared async MAVSDK client (connect, health, arm+takeoff, land+disarm confirmation, hold, offboard goto with telemetry-loss check). All steps time out with `FlightError`.
- `scripts/phase2_camera_test.py` + `scripts/run_phase2_test.sh`: acceptance test.

**Camera facts (measured):** 1280×960, 30 Hz, fx = fy = 539.94 px, cx = 640, cy = 480, no distortion. Topic `/world/<world>/model/x500_mono_cam_down_0/link/camera_link/sensor/camera/image`. **Orientation verified:** image up = vehicle forward, image right = vehicle right. Scale check: road edge 4.5 m away → 245 px at 10 m = 4.54 m.

**Tests executed:**
- `scripts/run_phase2_test.sh` (real PX4 SITL + Gazebo, `gz_x500_mono_cam_down`, world `aerosafe_field`, headless), 16:25-16:27.
- Viewer: window mode for 8 s on DISPLAY :1, then `--headless` for 5 s (16:28-16:29).
- Offline: `pytest tests/test_camera.py` → **12 passed** (synthetic messages, not simulation evidence).

**Test results: PASS 8 / 8 checks**
| Check | Result | Measured |
|---|---|---|
| A first frame | PASS | 0.05 s after subscribing |
| A ground acquisition | PASS | 151 frames / 5 s, 30.03 fps, 0 decode errors, intrinsics received |
| B bad format injected into live subscriber | PASS | 2 errors counted (`wrong length`, `unsupported pixel format 13`), status stayed OK |
| C acquisition in flight at 10 m | PASS | alt 10.03 m, 300 frames / 10 s, 29.98 fps, sim timestamps strictly increasing, 10 frames saved |
| E real frame quality | PASS | brightness ≈134, contrast ≈25, sharpness ≈340 |
| E low-quality frames flagged | PASS | black, uniform grey and white frames all rejected (synthetic frames through the same function) |
| D delayed delivery (Gazebo paused 3 s) | PASS | STALE while paused, no fresh frame returned, recovered after resume (max gap 3.39 s) |
| F camera disconnection (simulator stopped) | PASS | STALE, `wait_for_frame` returned None |
| Viewer window | works | 415 views shown, 30.1 fps |

**Evidence:**
- `experiments/results/phase2/phase2_summary_20261215_162626.json`
- `experiments/results/phase2/frames/` (`ground_view.png`, 10 in-flight PNGs at 10 m + overlays, `viewer/` snapshots incl. `viewer_window_last_162858.jpg`)
- `experiments/results/phase2/px4_events_20261215_162502.txt` (PX4 log extract: Ready for takeoff, armed, takeoff 10 m, landing, disarmed). Full logs `px4_sitl_*.log`, `*.gzsim.log` are git-ignored.

**Known issues:**
- Gazebo prints `GstCameraSystem: Failed to link GStreamer elements` (PX4's UDP video plugin). It does not affect the gz-transport topic.
- Quality thresholds are heuristics tuned on simulator images.
- The "incorrect format" and "low quality" cases are injected (synthetic) messages; the simulator never produced a bad frame by itself.
- `scripts/run_phase1_test.sh` (Mustafa's file, not changed) uses unanchored `pkill -f "gz sim"` / `"sleep infinity"`. These can also kill a shell whose command text contains those words. `scripts/sim_stop.sh` uses anchored patterns.

**Next phase:** Phase 3, YOLO hazard detection on these frames.
