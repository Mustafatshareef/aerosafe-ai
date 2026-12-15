"""Tests for Phase 3 hazard detection.

Uses a real Gazebo frame saved in Phase 2 (experiments/results/phase2/frames/), so it needs
yolo11n.pt but no running simulator. Run: .venv/bin/python -m pytest tests/test_perception.py -q
"""
import sys
from pathlib import Path

import cv2
import pytest
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from perception.detection.evaluation import match, summarize  # noqa: E402
from perception.detection.hazard_detector import HazardDetector  # noqa: E402

FRAME = ROOT / "experiments/results/phase2/frames/air_10m_seq1006.png"
CFG = yaml.safe_load(open(ROOT / "configs/perception.yaml"))


@pytest.fixture(scope="module")
def det():
    return HazardDetector(CFG, ROOT)


def test_class_mapping_verified(det):
    assert set(det.unsupported) == {"tree", "building"}
    for c in ("person", "bicycle", "motorcycle", "car", "bus", "truck"):
        assert c in det.names.values()


def test_structured_output_on_real_frame(det):
    img = cv2.imread(str(FRAME))
    r = det.detect(img, 40.436)
    assert r["ok"] and r["timestamp"] == 40.436
    assert (r["image_width"], r["image_height"]) == (1280, 960)
    people = [d for d in r["detections"] if d["class_name"] == "person"]
    assert len(people) >= 2                       # two people clearly visible in this frame
    for d in r["detections"]:
        x1, y1, x2, y2 = d["bbox"]
        assert 0 <= x1 < x2 <= 1280 and 0 <= y1 < y2 <= 960
        assert d["confidence"] >= CFG["conf_threshold"]


def test_inference_error_is_reported_not_empty(det, monkeypatch):
    def boom(*a, **k):
        raise RuntimeError("CUDA error (injected)")
    monkeypatch.setattr(det.model, "predict", boom)
    r = det.detect(cv2.imread(str(FRAME)), 1.0)
    assert r["ok"] is False and "injected" in r["error"] and r["detections"] == []


def test_point_in_box_matching():
    dets = [{"class_name": "person", "confidence": 0.9, "bbox": [100, 100, 200, 300]},
            {"class_name": "other:kite", "confidence": 0.5, "bbox": [500, 500, 600, 600]},
            {"class_name": "car", "confidence": 0.6, "bbox": [900, 100, 950, 150]}]
    gts = [{"id": "p", "hazard_class": "person", "u": 150, "v": 280},
           {"id": "t", "hazard_class": "tree", "u": 550, "v": 550},
           {"id": "c", "hazard_class": "car", "u": 300, "v": 700}]
    m = match(dets, gts)
    out = {d["class_name"]: d["outcome"] for d in m["detections"]}
    assert out == {"person": "TP", "other:kite": "other_object(tree)", "car": "FP"}
    s = summarize([m])
    assert s["person"]["recall"] == 1.0 and s["car"]["recall"] == 0.0 and s["tree"]["tp"] == 0
