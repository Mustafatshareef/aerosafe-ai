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

---

## Phase 3 — YOLO hazard detection
**Status:** IN PROGRESS. The pipeline works, but the completion criterion is **not met**: the pretrained model does not detect the plan's hazard classes reliably from the downward view, and it cannot detect tree or building at all.

**Implemented:**
- `perception/detection/hazard_detector.py`: `HazardDetector` (Ultralytics YOLO11n, CUDA). It maps COCO classes to plan classes, applies a configurable confidence threshold, and returns the plan's structured output (`timestamp` = image sim time, `image_width/height`, `detections[{class_name, confidence, bbox}]`, `inference_ms`, `ok`). An inference error returns `ok: false` + `error`, never an empty "safe" result. Any other COCO class is kept as `other:<name>` (treated as an obstacle). `draw_detections()` handles visualisation.
- `configs/perception.yaml`: model, device, imgsz 1280, conf 0.25, class mapping.
- **Class check (verified on `model.names`):** person, bicycle, motorcycle, car, bus, truck are in COCO. **tree and building are not.**
- `perception/detection/evaluation.py`: ground-truth matching (projected object position inside the box enlarged by max(25 %, 0.5 m)), per-class recall and precision.
- `perception/camera/gz_pose.py`: Gazebo truth pose, used **for evaluation only**.
- `experiments/scenarios/scenarios.yaml` + `scripts/make_world.py`: 14 scenarios. World scenarios S01-S08 are generated as `sim/worlds/as_*.sdf` with a ground-truth `*.objects.json`. Hazards are placed around a survey point at world (12, 0) so the take-off area stays clear. Car models were downloaded from Gazebo Fuel (Hatchback blue, SUV, Pickup, Prius Hybrid; < 6 MB into `~/.gz/fuel`).
- `sim/models/aerosafe_ground`: textured grass (procedural noise texture, 1.1 MB). **Why:** the plain ground had std = 0.00 grey levels, so an empty field could not be told apart from a blank or frozen frame. The first S13 run failed on exactly this (see Phase 5).
- `scripts/phase3_detection_eval.py`: flies over each world at 12 m and 18 m (offboard), 5 frames per altitude, detection + GT matching, annotated images, raw frames, JSONL, summary.

**Tests executed:**
- `scripts/phase3_detection_eval.py` on 6 worlds (S02-S07), real PX4 SITL + Gazebo, 16:47-16:55: **60 frames, 6/6 flights OK**.
- `pytest tests/test_perception.py` → 4 passed (real Phase 2 frame + model; injected inference error; matching logic).

**Test results** (`experiments/results/phase3/phase3_summary_20261215_164716.json`; textured worlds; GT projected with the Gazebo truth pose):

| GT class | GT instances (frames × objects) | detected as correct class | recall | detected as some other class |
|---|---|---|---|---|
| person | 80 | 3 | **0.037** | 20 more (mostly `bird`) |
| car | 60 | 0 | **0.0** | 38 (`cell phone`) |
| tree | 40 | 0 | **0.0** | 0 |
| building | 20 | 0 | **0.0** | 0 |

- Person precision 0.75 (3 of 4 `person` boxes on a real person). `other:*` boxes: 62, of which 4 were on no object.
- Altitude: person seen as any object 16/40 at 12 m vs 7/40 at 18 m.
- Inference (RTX 4050, imgsz 1280): mean 12.06 ms, p95 32.96 ms, max 41.1 ms (≈ 83 FPS model only).
- **mAP is not computed:** we have object positions, not annotated boxes.

**Interpretation (measured, not assumed):** COCO YOLO11n was trained on mostly side/oblique photos. From a nadir camera at 12-18 m, people are 15-30 px "blobs" that it calls bird or airplane, and cars become `cell phone`. Treating every class as an obstacle saves part of this (cars found as an obstacle 63 %), but trees, buildings and most people are missed. **A missed hazard is invisible to the planner.**

**Evidence:** `experiments/results/phase3/` (`phase3_summary_20261215_164716.json`, `phase3_detections_20261215_164716.jsonl`, `images/` with boxes + GT crosses, `raw/` frames). The earlier run on untextured worlds with EKF-based GT is kept in `superseded_untextured/` and is **not** used for the numbers above.

**Known issues / blocker:** detecting the plan classes from a downward view needs fine-tuning. This was not done in this session (time). Exact next step:
1. Generate random scenario worlds with `make_world.py`.
2. Fly a capture grid at 8-20 m.
3. Auto-label boxes by projecting each object's 3D box with the Gazebo truth pose. This needs measured object sizes per Fuel model.
4. Train `yolo11n` on person/car/tree/building (≤ 30 min, small epochs).
5. Evaluate on held-out worlds with `yolo val` (gives real mAP).

**Next phase:** Phase 4 (does not depend on detector quality for its own logic).

---

## Phase 4 — Safe landing point selection
**Status:** COMPLETED for the plan's criterion: it selects a valid region in controlled test images, rejects unsafe candidates, and reports when no site exists. **Real-world safety is limited by Phase 3 recall** (see results).

**Implemented:**
- `planning/ground_projection.py`: pixel ↔ ground (NED) using camera_info intrinsics + altitude + heading. Assumptions are documented in `planning/README.md`: flat ground, nadir camera, tilt gate 8°, no distortion. Pixel distances are never used as metres.
- `planning/candidate_generator.py`: 1 m ground grid over the camera footprint.
- `planning/hazard_evaluator.py`: detection boxes → ground rectangles; per-class margins (person 3 m, car 2 m, …, other 1.5 m); landing region = 0.6 m footprint + uncertainty (0.5 m + 0.04 m/m off-centre); rejects `not_observable`, `overlaps_*`, `too_close_*`.
- `planning/landing_scorer.py`: configurable score (clearance, visibility, validity, uncertainty, boundary, distance; weights in `configs/planner.yaml`).
- `planning/landing_selector.py`: `plan()` with preconditions (perception ok, image quality ok, intrinsics, altitude range, tilt, time budget). On failure it returns a reason and no target. Strategies `scored` / `nearest_valid` / `random_any`. `draw_plan()` shows hazards, margins, rejected (red), valid (green) and selected (blue) candidates, and the score.
- `scripts/run_planner.py` (one image), `scripts/phase4_planner_eval.py` (real frames vs GT).

**Tests executed:**
- `pytest tests/test_planning.py` → **19 passed**. Controlled cases: empty scene; hazard below the vehicle; every valid candidate respects every margin; unknown object treated as a hazard; full coverage → `no_valid_landing_site`; perception failure, bad image, low/NaN altitude, tilt → failure; planner timeout; observability; NED target with yaw; all strategies.
- `pytest tests/test_integration.py` → 2 passed (real Gazebo frame → detector → planner).
- `scripts/phase4_planner_eval.py` on the 12 real Phase 3 frames (geometry from the Gazebo truth pose).

**Test results** (`experiments/results/phase4/phase4_summary_20261215_165603.json`):
- Controlled cases on real frames: full-coverage hazard → `no_valid_landing_site` (PASS); perception failure → `perception_failed` (PASS).
- Planning time: mean 3.4 ms (scored).
- **Ground-truth safety of the selected target** (landing region does not touch any real object):

| strategy | frames | truly safe | rate |
|---|---|---|---|
| scored (proposed) | 12 | 6 | 0.50 |
| nearest_valid | 12 | 1 | 0.08 |
| random_any (baseline, ignores hazards) | 12 | 12 | 1.00 |

  All 6 unsafe `scored` picks were on objects the detector **missed** (oak tree ×2, building ×2, hatchback ×1, person ×1 at 18 m). **This comparison is not evidence that random is better.** In these scenarios all objects are clustered around the image centre, and `scored` prefers the centre (distance term), so with a weak detector it lands next to undetected objects. 12 frames is also a very small sample. A fair comparison needs layouts where free space is not mostly at the image edges, and a detector that sees the hazards.

**Evidence:** `experiments/results/phase4/` (summary JSON, 12 plan visualisations, `controlled_full_coverage.jpg`).

**Known issues:** flat-ground and nadir assumptions; projected box areas of tall objects are conservative; safety bounded by detector recall (Phase 3).

**Next phase:** Phase 5.

---

## Phase 5 — Complete emergency landing pipeline
**Status:** COMPLETED as integration. The criterion is met: a simulated emergency triggers the full pipeline, and the UAV selects a valid site (per its planner), navigates there, re-verifies and lands. **The pipeline is NOT safe yet.** It landed on an undetected tree (S04), a building roof (S05) and next to an undetected person (S14) (see Phase 6). Its safety is limited by Phase 3 detection.

**Implemented:**
- `control/emergency_manager.py`: reproducible simulated triggers: battery (linear 60 % − 2 %/s, critical < 40 % → fires 10 s into normal flight), timer, manual flag file. Latched.
- `control/landing_controller.py`: explicit state machine IDLE → NORMAL_FLIGHT → EMERGENCY_DETECTED → IMAGE_ACQUISITION → HAZARD_DETECTION → LANDING_SITE_PLANNING → TARGET_VALIDATION → NAVIGATION_TO_TARGET → (re-verify at 8 m) → LANDING → LANDED, plus PERCEPTION_, PLANNING_, NAVIGATION_, COMMUNICATION_, LANDING_FAILURE. Every failure → PX4 Hold + reason; no target is invented and there is no descent without re-verification. Entry/exit/timeout table in `docs/emergency_pipeline.md`. JSONL event log for every transition.
- `control/mavsdk_client.py`: offboard `goto_ned` with telemetry-age check, hold, tilt from attitude, telemetry-freeze injection (for S12).
- `scripts/run_full_pipeline.py`: scenario runner (simulator start/stop, camera, detector, pipeline, CPU/RAM/GPU sampling, Gazebo truth at the end for evaluation).
- `configs/emergency.yaml`.

**Tests executed:**
- `pytest tests/test_emergency.py` → 5 passed (trigger timing, latch, timer, manual, state table).
- S13 run 1 (16:42, **untextured ground**): **PERCEPTION_FAILURE `low_quality:low_contrast`** at the 8 m re-check, because the plain ground had zero contrast. The quality gate worked as designed. This led to the textured ground (Phase 3).
- S13 run 2 (16:45, textured): **LANDED**. Emergency → target selected 2.22 s, navigation 6.56 s, landing 15.7 s, emergency → landed 26.65 s, landing error 0.16 m (EKF). Simulator truth: touchdown 2.78 m from the nearest object (a hatchback that the detector **missed**).

**Evidence:** `experiments/results/phase5/S13_emergency_in_flight_20261215_164242_*` (failure run) and `..._164524_*` (events JSONL, det/plan images, summary JSON). Phase 6 adds 14+ more runs.

**Known issues:** see Phase 6. In addition, the communication-loss test is injected at the client level (the link is not actually cut), and the PX4 EKF differs from the simulator truth by about 1 m.

**Next phase:** Phase 6.

---

## Phase 6 — Evaluation, results, video and write-up
**Status:** IN PROGRESS. Scenarios, raw logs, evaluation script, metrics tables, demo video and a draft report exist. Not finished: related work and references, fine-tuned perception, more repetitions per scenario, and a fair baseline comparison.

**Implemented:**
- `experiments/scenarios/scenarios.yaml`: all 14 plan scenarios (S01-S08 worlds, S09-S14 runtime injections).
- `scripts/run_phase6_scenarios.sh`: runs scenarios end to end (fresh simulator per run).
- `scripts/phase6_evaluate.py` → `experiments/metrics/scenario_runs.csv` + `metrics.md`. Every number is read from run files. It adds **simulator-truth safety**: vehicle on the ground, no overlap with any object (incl. the S14 injected person), class margin kept, touchdown not more than 2 m from the target.
- `scripts/record_pipeline_video.py`: records the real simulated downward-camera stream during a run, with the state-machine state drawn on top → `experiments/results/phase6/demo_S13_emergency_in_flight_20261215_171549.mp4` (58 s, 640×480). It records the camera, not the Gazebo GUI. The position shown is from the last logged event.
- `docs/technical_report.md` (draft, 18 sections; related work and references not written).

**Tests executed (real PX4 SITL + Gazebo, 2026-12-15 16:56-17:31):** all 14 scenarios once (16:56-17:14), the S13 video run, then S02, S03, S06, S07, S13, S14, S08 a second time (17:17-17:27). After the touchdown check was added (see below), S04 and S05 were run again (17:28-17:31). **24 runs in total, each with a fresh simulator.**

**Test results** (`experiments/metrics/metrics.md`):
- First 22 runs: expected final state reached **22/22**. Landing scenarios 16/16 `LANDED`; failure scenarios 6/6 reached the right failure state: S08 → PLANNING_FAILURE ×2, S09 → PERCEPTION_FAILURE (`stale_image`), S10 → PERCEPTION_FAILURE (`yolo_inference_failed`), S11 → PLANNING_FAILURE (`planner_timeout`), S12 → COMMUNICATION_FAILURE (`telemetry lost`). Each ended in PX4 Hold.
- **Truly safe landings (simulator truth): 13/16 in the first 22 runs (13/18 including the S04/S05 re-runs). Class margin also kept: 10/16 (10/18).**
  - S04 trees: **landed on top of the undetected oak tree** (true altitude 4.68 m after "LANDED").
  - S05 buildings: **landed on the roof of the undetected building** (true altitude 5.99 m).
  - **Touchdown check added (17:30, `control/landing_controller.py`):** if the EKF relative altitude at touchdown is > 1 m, or the touchdown is > 2 m from the target, the result is LANDING_FAILURE instead of LANDED. On re-run, S04 and S05 now end in **LANDING_FAILURE `touchdown_above_ground_level`** (rel alt 4.34 m, 6.01 m). The vehicle still lands on the tree and the roof (it cannot see them), but it no longer reports success. The far-from-target rule would have flagged S14 run 2; S14 was not re-run.
  - S14 target invalid: the person spawned at the target was **not detected** in either run. Run 1 touched down 0.05 m from the person (no contact by our geometry, margin violated). Run 2 **descended onto the person** and was pushed 8.66 m away (yaw changed 25°). **Re-verification never caught the new hazard (0/2).**
  - S07 ×2: landed about 2.0 m from an undetected person (no contact, 3 m margin violated).
- Timing (landing runs): emergency → target selection ≈ 2.2 s; planning 1-3 ms; navigation 2.9-6.9 s; emergency → landed 14.8-35.0 s. Emergency detection delay 0.0 s (the trigger is checked in the same loop).
- Landing error (target vs touchdown, PX4 local position): mean 0.88 m, max 8.66 m over 18 touchdowns (excluding the S04 and S14-2 anomalies, the errors are 0.05-1.05 m).
- Resources: system CPU mean 8.6 %, RAM ~6.6 GB used, pipeline process GPU memory reserved max 168 MB (RTX 4050), YOLO inference mean 12 ms (Phase 3).

**Evidence:** `experiments/results/phase6/` (per run: `*_summary.json`, `*_events.jsonl`, `*_det.jpg`, `*_plan.jpg`; `batch_run*.out`; the demo MP4), `experiments/metrics/`.

**Known issues / what NOT to trust:**
- `LANDED` is not the same as safe. Use the truth columns.
- 1-3 runs per scenario. The rates are indicative only.
- The Phase 4 strategy comparison is confounded (see Phase 4). A proper comparison is not done.
- S08 failed through `best_score_below_minimum`, not through all hazards being detected.

**Remaining tasks (in order):**
1. Fine-tune the detector on auto-labelled simulator frames (see Phase 3) and re-run Phases 3-6.
2. Add tree/building handling (detector classes or a height/segmentation cue).
3. ≥ 5 repetitions per scenario with randomised layouts.
4. Fair baseline comparison.
5. Related work + references.
6. Gazebo GUI screen recording for the video.

---

## المهام الجاية (بالترتيب، قرار مصطفى 2026-12-15)
تبدي بعد عرض المادة (2026-12-16). كلها بالمحاكاة فقط.

1. **fine-tuning لـ YOLO11n على صور المحاكاة مع labels تلقائية** للكلاسات person و car و tree و building:
   - نقيس أبعاد كل موديل Fuel.
   - نولّد عوالم عشوائية بـ `scripts/make_world.py`.
   - نطيّر شبكة تصوير على ارتفاعات 8 إلى 20 m.
   - نسوي labels تلقائية بإسقاط صندوق كل جسم الثلاثي الأبعاد بالموقع الحقيقي من Gazebo.
   - ندرّب أقل من 30 دقيقة.
   - نقيّم بـ `yolo val` على عوالم محجوزة للاختبار، وهذا يعطي mAP حقيقي.
   - نعيد المراحل 3 و 4 و 6 بالموديل الجديد.
2. **فحص هندسي لاستواء الأرض تحت موقع الهبوط**، بكاميرا عمق تحتانية أو rangefinder. الشجرة والسطح ما ينحلّون بـ YOLO بس، فهذا يعالج فشل S04 (الدرون نزل فوق شجرة) و S05 (نزل على سطح). الهيكل الجديد يكون موديل جديد تحت `sim/models/`، بدون ما نغيّر `~/PX4-Autopilot`.
3. **تجربة yolo11n-obb (مدرّب على DOTA) لكشف المركبات من فوق**، لأنه مذكور بالبروبوزال. الموديل يحتاج تحميل، ولازم نفحص المساحة قبل.
4. **مراجعة نتيجة المقارنة بالمرحلة 4** (random_any 12/12 مقابل scored 6/12): هل السبب تصميم السيناريو (الأجسام متجمعة بنص الصورة)، لو بالمخطط نفسه (مثلاً وزن المسافة يسحب الهدف للمركز). نحتاج سيناريوهات المساحة الفارغة بيها مو بس على الأطراف، وتكرارات أكثر.
5. **تحليل فشل إعادة التحقق بـ S14:** الشخص اللي انضاف تحت الدرون ما انكشف من 8 m ولا مرة (0/2)، وبالتشغيلة الثانية الدرون نزل عليه. نحتاج نعرف: هل السبب الكاشف (منظور الرأس من فوق)، لو ارتفاع التحقق، لو منطق `valid_below`.
