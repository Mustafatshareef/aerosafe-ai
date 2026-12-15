# Emergency landing pipeline (Phase 5)

Simulation only (PX4 SITL + Gazebo). Code: `control/landing_controller.py`.
Runner: `scripts/run_full_pipeline.py --scenario <id>`. Configs: `configs/emergency.yaml`,
`configs/planner.yaml`, `configs/perception.yaml`, `configs/camera.yaml`.

## Components and interfaces
| Component | File | Interface |
|---|---|---|
| Flight control | `control/mavsdk_client.py` | async `connect`, `wait_health`, `arm_and_takeoff`, `goto_ned` (offboard), `hold`, `land_and_disarm`; cached `VehicleState` (NED, altitude, yaw, tilt, in_air, armed) |
| Emergency trigger | `control/emergency_manager.py` | `start()`, `check() -> bool` (latched), `reason` |
| Camera | `perception/camera/gz_camera.py` | `latest(max_age_s) -> Frame` (BGR, sim time, receive time, quality) |
| Hazard detection | `perception/detection/hazard_detector.py` | `detect(image, t) -> {ok, detections[], inference_ms}` |
| Planner | `planning/landing_selector.py` | `plan(detection, quality, alt, K, cfg, yaw, north, east, tilt) -> {ok, reason, selected{north_m, east_m, score...}}` |

## States
| State | Entry | Exit | Timeout / failure |
|---|---|---|---|
| IDLE | start | connected, healthy, at cruise altitude | connect, health or takeoff timeout → COMMUNICATION_FAILURE |
| NORMAL_FLIGHT | airborne | emergency trigger | telemetry lost → COMMUNICATION_FAILURE; 60 s without a trigger → end (no emergency) |
| EMERGENCY_DETECTED | trigger | vehicle stopped, tilt < 2° (min 2 s, max 6 s) | continues after 6 s |
| IMAGE_ACQUISITION | stopped | frame taken after the request, age < 0.5 s, quality OK | 3 s → PERCEPTION_FAILURE (`camera_unavailable`, `stale_image`, `low_quality`) |
| HAZARD_DETECTION | frame | detector ok | error → PERCEPTION_FAILURE `yolo_inference_failed`; > 2 s → `detection_timeout` |
| LANDING_SITE_PLANNING | detections | valid target | PLANNING_FAILURE (`no_valid_landing_site`, `planner_timeout`, `vehicle_tilt_too_large` …) |
| TARGET_VALIDATION | target | finite, ≤ 25 m away, candidate valid | PLANNING_FAILURE `target_invalid` |
| NAVIGATION_TO_TARGET | validated target | above the target at cruise altitude, then down to 8 m | 60 s → NAVIGATION_FAILURE; telemetry older than 2 s → COMMUNICATION_FAILURE |
| (verify) | at 8 m above the target | fresh frame → plan → a valid candidate within 1.5 m below the vehicle | not valid → replan from the new frame (max 2), then PLANNING_FAILURE |
| LANDING | verified | PX4 land, `in_air == False`, `armed == False`, touchdown rel. altitude ≤ 1 m and ≤ 2 m from the target | 90 s → LANDING_FAILURE; touchdown above ground level (tree, roof) or far from the target → LANDING_FAILURE |
| LANDED | touchdown + disarm | — | landing error recorded |

**Failure states** (PERCEPTION_, PLANNING_, NAVIGATION_, COMMUNICATION_, LANDING_FAILURE):
PX4 Hold (loiter in place), log the reason, hold for `safe_hold_s` (8 s), end the run.
The system never invents a target and never descends without a verified target. In the
simulator the experiment ends there and the simulator is stopped. A real system would need
an operator or a higher-level fallback at that point.

## Logging
Each run writes `experiments/results/<phase>/<run_id>_events.jsonl` (every entry, exit and
event with time, state, NED position and yaw), `<run_id>_*_det.jpg` / `_plan.jpg` (detections
and plan for every perception cycle) and `<run_id>_summary.json` (result, metrics, resources,
versions).

## Failure injections (Phase 6 scenarios)
| Scenario | Injection | Real or injected |
|---|---|---|
| S09 camera failure | camera subscription stopped after the emergency | real loss of frames in the pipeline |
| S10 YOLO failure | detector returns `ok=False` | injected in the pipeline |
| S11 planner failure | planner time budget set to 0 | injected |
| S12 communication | position telemetry updates ignored by the client during navigation | injected at the client; the MAVLink link stays up, so Hold still works |
| S14 target invalid | a person is spawned in Gazebo at the selected target | real simulator event |

## Simulated trigger limitation
The battery trigger is a linear model (60 % − 2 %/s, critical below 40 %, so it fires 10 s
after normal flight starts). It is reproducible. It does not model the energy needed to reach
the landing site, and PX4's own battery failsafe is not used.
