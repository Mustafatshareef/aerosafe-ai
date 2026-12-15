# Safe landing point selection (Phase 4)

Simulation only. Pipeline: `candidate_generator` → `hazard_evaluator` → `landing_scorer` →
`landing_selector.plan()`. Parameters: `configs/planner.yaml`.

## Pixels to metres (ground-plane projection)
`ground_projection.py` uses the camera intrinsics from `camera_info` (fx = fy = 539.94 px,
cx = 640, cy = 480) and the vehicle altitude:

    forward = -(v - cy) / fy * h        right = (u - cx) / fx * h

then rotates by the heading into local NED. **Assumptions:**
1. **Flat ground at height 0.** True in the test worlds. Not true for real terrain.
2. **Nadir camera.** Roll and pitch are ignored. Frames with tilt > `max_tilt_deg` (8°) are
   rejected. At 10 m, 2° of tilt moves the ground point by about 0.35 m. This is covered by
   `position_uncertainty_m` plus `uncertainty_per_m` × distance from the image centre.
3. **Pinhole model, no distortion.** The Gazebo camera has no distortion.
4. **Altitude = PX4 relative altitude** (EKF, home at ground level).

Verified in Phase 2: a road edge 4.5 m away was measured at 4.54 m from a 10 m frame. In
Phase 3, ground-truth objects projected with this model fell on the cars and people in the
images (see `experiments/results/phase3/images/`).

## Hazards on the ground
Each detection box is projected to the ground as an axis-aligned rectangle in
(forward, right). For a tall object (person, tree) the box also covers its lean away from the
image centre, so the area is larger than the footprint. This is conservative. Any other COCO
class (`other:<name>`) is also a hazard with the default margin. **A missing detection is
never read as "safe" when perception failed or the image quality is bad.** If the detector
simply misses an object (for example a car seen from above), the planner cannot know it is
there. This limitation is measured in Phase 4 (see the progress report).

## Landing region and rejection
The required region around a candidate has radius `footprint (0.6 m) + uncertainty`, where
uncertainty is 0.5 m + 0.04 m per metre from the image centre. A candidate is rejected if:
- `not_observable`: the region is not fully inside the image (20 px border);
- `overlaps_<class>`: the region touches a hazard rectangle;
- `too_close_<class>`: the gap to a hazard is smaller than that class's margin
  (person 3 m, car 2 m, truck/bus 2.5 m, other 1.5 m).

The whole plan fails (no target is invented) on `perception_failed`,
`image_quality_insufficient`, `no_camera_intrinsics`, `altitude_out_of_range`,
`vehicle_tilt_too_large`, `planner_timeout`, `no_valid_landing_site` and
`best_score_below_minimum`.

## Score
    Landing Score = 1.0*clearance + 0.3*visibility + 0.2*validity
                    - 0.3*uncertainty - 0.2*boundary - 0.2*distance
- **clearance:** min(free metres beyond the margin, 8) / 8
- **visibility:** distance to the image border in region diameters, capped at 1
- **boundary:** 1 − visibility
- **uncertainty:** uncertainty_m / 2 m
- **distance:** ground distance from the vehicle / half the image width on the ground

The score ranks the grid candidates (1 m step) **inside the current image only**. It does not
search for a globally safest site.

## Strategies (Phase 6 comparison)
- `scored`: the score above (proposed method).
- `nearest_valid`: the valid candidate closest to the vehicle.
- `random_any`: a random candidate in view, hazards ignored (baseline).

## Tools
- `scripts/run_planner.py IMAGE --alt H [--yaw Y]`: plan on one image and save the visualisation.
- `scripts/phase4_planner_eval.py`: planner on the real Phase 3 frames, checked against the
  ground truth.
- `tests/test_planning.py`: 19 unit tests with controlled cases.
