# Perception

Simulation only.

- `camera/`: downward camera acquisition, viewer and quality checks (Phase 2). See `camera/README.md`.
- `detection/hazard_detector.py`: YOLO hazard detection (Phase 3). Config: `configs/perception.yaml`.
- `detection/evaluation.py`: matches detections to the simulator ground truth (Phase 3 evaluation).

The demo files in this folder (`yolo_gz_camera.py`, `yolo_depth.py`, `perception_node.py`,
`perception_node_v2.py`) belong to the AI-course demo. They are not used by, or changed for,
the master-plan pipeline.

## Model and classes (verified 2026-12-15)
`yolo11n.pt` is Ultralytics YOLO11n pretrained on COCO (80 classes).

| Plan class | In COCO? | Handling |
|---|---|---|
| person, bicycle, motorcycle, car, bus, truck | yes | mapped 1:1 |
| tree | **no** | cannot be detected by this model |
| building | **no** | cannot be detected by this model |

Every other COCO class detected with confidence ≥ 0.25 is kept as `other:<name>` and treated
as an obstacle by the planner. This is conservative. It is not a tree or building detector,
although in some frames trees were detected as `other:kite` or similar.

**Not done (honest gap):** fine-tuning for tree and building, and for top-down vehicles (see
the Phase 3 results). It needs an annotated aerial dataset. A possible route that stays inside
the limits: auto-label simulator frames from the world ground truth, using the
`experiments/results/phase3/raw/` frames and the `sim/worlds/*.objects.json` positions.

## Output format
```json
{"timestamp": 36.3, "image_width": 1280, "image_height": 960, "model": "yolo11n.pt", "ok": true,
 "inference_ms": 11.5,
 "detections": [{"class_name": "person", "confidence": 0.82, "bbox": [x1, y1, x2, y2],
                 "coco_name": "person", "hazard": true}]}
```
`timestamp` is the simulation time from the image header. If inference fails, the result is
`ok: false` with an `error` field. The pipeline treats that as a PERCEPTION_FAILURE, never as
an empty, safe scene.

## Evaluation
`scripts/phase3_detection_eval.py` flies over the scenario worlds and saves `images/`
(detections plus GT crosses), `raw/` frames, `phase3_detections_*.jsonl` (one structured
result per frame, with GT matching) and `phase3_summary_*.json`.
