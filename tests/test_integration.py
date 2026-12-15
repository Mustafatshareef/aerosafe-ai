"""Offline integration test: real Gazebo frame -> HazardDetector -> planner.

Uses a frame saved in Phase 2 and the real YOLO model; no simulator. This checks that the
interfaces fit together. It is NOT flight evidence (see experiments/results/phase5|6).
Run: .venv/bin/python -m pytest tests/test_integration.py -q
"""
import math
import sys
from pathlib import Path

import cv2
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from perception.camera.frame import frame_quality  # noqa: E402
from perception.detection.hazard_detector import HazardDetector  # noqa: E402
from planning.ground_projection import Intrinsics  # noqa: E402
from planning.landing_selector import plan  # noqa: E402

K = Intrinsics(539.9363, 539.9363, 640.0, 480.0, 1280, 960)
FRAME = ROOT / "experiments/results/phase2/frames/air_10m_seq1006.png"   # taken at 10.03 m
PCFG = yaml.safe_load(open(ROOT / "configs/planner.yaml"))


def test_frame_to_target():
    det = HazardDetector(yaml.safe_load(open(ROOT / "configs/perception.yaml")), ROOT)
    img = cv2.imread(str(FRAME))
    d = det.detect(img, 40.436)
    q = frame_quality(img)
    assert d["ok"] and q["ok"]
    r = plan(d, q, 10.03, K, PCFG, yaw_deg=90.0)
    assert r["ok"], r["reason"]
    s = r["selected"]
    # the selected region keeps every margin to every detected hazard
    for h in r["hazards"]:
        gap = h.distance(s["fwd_m"], s["right_m"]) - s["region_radius_m"]
        assert gap >= h.margin_m - 1e-6
    # target is inside the image and its NED point matches the body offset at yaw 90 (east)
    assert 0 < s["u"] < 1280 and 0 < s["v"] < 960
    assert math.isclose(s["east_m"], s["fwd_m"], abs_tol=0.02)
    assert math.isclose(s["north_m"], -s["right_m"], abs_tol=0.02)


def test_detector_failure_blocks_planning():
    img = cv2.imread(str(FRAME))
    r = plan({"ok": False, "error": "x", "detections": []}, frame_quality(img), 10, K, PCFG)
    assert not r["ok"] and r["selected"] is None
