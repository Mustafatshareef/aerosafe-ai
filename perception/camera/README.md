# Downward camera (Phase 2)

Simulation only. Python receives the Gazebo downward camera through gz-transport
(system packages `gz.transport13`, `gz.msgs10`; the project venv sees them).

## Camera
- PX4 airframe `gz_x500_mono_cam_down` (4014). PX4 model `mono_cam` mounted at pitch +90°:
  1280×960, horizontal FOV 1.74 rad, 30 Hz, no distortion.
- `camera_info` (measured): fx = fy = 539.94 px, cx = 640, cy = 480.
- Topics (world `W`, checked with `gz topic -l`):
  `/world/W/model/x500_mono_cam_down_0/link/camera_link/sensor/camera/image` and `.../camera_info`.
- **Orientation (verified from a 10 m frame against known object positions in
  `sim/worlds/aerosafe_field.sdf`):** image up = vehicle forward, image right = vehicle right.
  A road edge 4.5 m from the vehicle appeared 245 px from the image centre at 10 m altitude:
  245 / 539.94 × 10 = 4.54 m.

## Files
| File | Purpose |
|---|---|
| `frame.py` | `Frame` type, `decode_image` (RGB/BGR/RGBA/BGRA/L 8-bit, size checks), `frame_quality` (brightness, contrast, Laplacian sharpness) |
| `gz_camera.py` | `GzCamera`: subscriber, timestamps (sim header time + host receive time), seq, FPS, max gap, status `NO_DATA/OK/STALE`, intrinsics |
| `viewer.py` | overlay: status, resolution, FPS, sim time, age, decode errors |
| `../../scripts/run_camera_viewer.py` | real-time viewer (window) or `--headless` snapshots |
| `../../configs/camera.yaml` | topics, stale timeout, quality thresholds |

## Run
```bash
scripts/sim_start.sh /tmp/px4.log gz_x500_mono_cam_down aerosafe_field --gui   # no venv active
.venv/bin/python scripts/run_camera_viewer.py --world aerosafe_field            # q quits, s saves
scripts/sim_stop.sh
```
Acceptance test: `scripts/run_phase2_test.sh` (starts and stops the simulator itself).
Offline unit tests: `.venv/bin/python -m pytest tests/test_camera.py -q`.

## Failure handling
- Wrong size or format: `FrameFormatError`, counted in `decode_errors`, the callback never crashes.
- No frame for more than `stale_after_s` (1 s): status `STALE`. `latest(max_age_s)` then returns
  `None`, so later phases never use an old image.
- Low-quality frame: `quality.ok = False` with reasons (`too_dark`, `overexposed`,
  `low_contrast`, `low_sharpness`). The thresholds are simulator heuristics.

## Limitations
- The quality thresholds were tuned only on simulator images.
- The window viewer needs a display. Tested on 2026-12-15 with a window on DISPLAY :1 for 8 s:
  415 views shown, camera at 30.1 fps. The last view was saved as
  `experiments/results/phase2/frames/viewer/viewer_window_last_162858.jpg`.
  A person did not look at the window during the test.
- Gazebo prints `GstCameraSystem ... Failed to link GStreamer elements`. This is PX4's UDP video
  stream plugin and does not affect the gz-transport topic used here.
