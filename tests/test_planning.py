"""Unit tests for Phase 4 planning (controlled synthetic inputs, no simulator).
Run: .venv/bin/python -m pytest tests/test_planning.py -q
"""
import math
import sys
from pathlib import Path

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from planning.ground_projection import (Intrinsics, body_to_ned, ned_to_pixel,  # noqa: E402
                                        pixel_to_body, pixel_to_ned)
from planning.landing_selector import plan, public  # noqa: E402

K = Intrinsics(539.9363, 539.9363, 640.0, 480.0, 1280, 960)   # measured camera_info
CFG = yaml.safe_load(open(ROOT / "configs/planner.yaml"))
GOOD = {"ok": True, "reasons": []}


def det(*boxes, ok=True):
    return {"ok": ok, "detections": [{"class_name": c, "confidence": 0.9, "bbox": list(b)}
                                     for c, b in boxes], "error": None if ok else "boom"}


# ---- projection -------------------------------------------------------------------
def test_centre_pixel_is_below_vehicle():
    assert pixel_to_body(640, 480, 10, K) == (0.0, 0.0)


def test_phase2_scale_check():
    # Phase 2: road edge 4.5 m to the right appeared at u = 885 px from 10 m
    f, r = pixel_to_body(885, 480, 10, K)
    assert abs(r - 4.54) < 0.02 and abs(f) < 1e-9


def test_roundtrip_with_yaw():
    for yaw in (0, 37, 90, 180, -120):
        n, e = pixel_to_ned(300, 200, 12, yaw, K, 3.0, -2.0)
        u, v = ned_to_pixel(n, e, 12, yaw, K, 3.0, -2.0)
        assert abs(u - 300) < 1e-6 and abs(v - 200) < 1e-6


def test_body_to_ned_heading_east():
    dn, de = body_to_ned(5, 0, 90)     # 5 m forward while facing east
    assert abs(dn) < 1e-9 and abs(de - 5) < 1e-9


# ---- selection --------------------------------------------------------------------
def test_empty_scene_selects_near_centre():
    r = plan(det(), GOOD, 10, K, CFG)
    assert r["ok"] and r["counts"]["hazards"] == 0
    s = r["selected"]
    assert math.hypot(s["fwd_m"], s["right_m"]) <= 1.0 + 1e-9


def test_hazard_below_vehicle_moves_target_away():
    r = plan(det(("person", (600, 430, 680, 530))), GOOD, 10, K, CFG)
    assert r["ok"]
    s = r["selected"]
    assert s["clearance_m"] >= 0 and s["valid"]
    assert math.hypot(s["fwd_m"], s["right_m"]) > CFG["hazard_margin_m"]["person"]
    assert r["counts"]["rejection_reasons"].get("overlaps_person", 0) > 0


def test_every_valid_candidate_respects_margins():
    r = plan(det(("person", (600, 430, 680, 530)), ("car", (200, 100, 400, 260))), GOOD, 10, K, CFG)
    for c in r["candidates"]:
        if c.valid:
            for h in r["hazards"]:
                assert h.distance(c.fwd, c.right) - c.region_radius_m >= h.margin_m - 1e-9


def test_unknown_object_is_treated_as_hazard():
    r = plan(det(("other:kite", (600, 430, 680, 530))), GOOD, 10, K, CFG)
    assert r["counts"]["rejection_reasons"].get("overlaps_other:kite", 0) > 0


def test_full_coverage_reports_no_site():
    r = plan(det(("person", (0, 0, 1280, 960))), GOOD, 10, K, CFG)
    assert not r["ok"] and r["reason"] == "no_valid_landing_site" and r["selected"] is None


@pytest.mark.parametrize("d,q,alt,tilt,reason", [
    (det(ok=False), GOOD, 10, 0, "perception_failed"),
    (None, GOOD, 10, 0, "perception_failed"),
    (det(), {"ok": False, "reasons": ["too_dark"]}, 10, 0, "image_quality_insufficient"),
    (det(), GOOD, 1.0, 0, "altitude_out_of_range"),
    (det(), GOOD, float("nan"), 0, "altitude_out_of_range"),
    (det(), GOOD, 10, 20, "vehicle_tilt_too_large"),
])
def test_preconditions_fail_safely(d, q, alt, tilt, reason):
    r = plan(d, q, alt, K, CFG, tilt_deg=tilt)
    assert not r["ok"] and r["reason"] == reason and r["selected"] is None


def test_planner_timeout():
    r = plan(det(), GOOD, 10, K, CFG, time_budget_s=0.0)
    assert not r["ok"] and r["reason"] == "planner_timeout"


def test_region_must_be_observable():
    r = plan(det(), GOOD, 10, K, CFG)
    for c in r["candidates"]:
        if c.valid:
            assert c.u - c.region_radius_px >= CFG["image_border_px"] - 1e-6


def test_target_in_ned_uses_vehicle_pose():
    r = plan(det(("person", (600, 430, 680, 530))), GOOD, 10, K, CFG, yaw_deg=90,
             veh_north=5, veh_east=12)
    s = r["selected"]
    dn, de = body_to_ned(s["fwd_m"], s["right_m"], 90)
    assert abs(s["north_m"] - (5 + dn)) < 0.01 and abs(s["east_m"] - (12 + de)) < 0.01


def test_strategies_and_json_safe():
    d = det(("person", (600, 430, 680, 530)))
    for st in ("scored", "nearest_valid", "random_any"):
        r = plan(d, GOOD, 10, K, CFG, strategy=st, seed=3)
        assert r["ok"]
        import json
        json.dumps(public(r))
