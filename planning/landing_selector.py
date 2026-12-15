"""Safe landing point selection (Phase 4): generate -> evaluate -> score -> rank -> select.

plan() never invents a target: on any failed precondition or when no candidate meets the
constraints it returns ok=False with a reason (PLANNING_FAILURE upstream).
Strategies (for the Phase 6 comparison):
  scored         proposed hazard-aware score (default)
  nearest_valid  valid candidate closest to the point below the vehicle
  random_any     uniformly random candidate in view, hazards ignored (baseline)
"""
from __future__ import annotations

import math
import random
import time
from dataclasses import asdict

import cv2
import numpy as np

from planning.candidate_generator import Candidate, generate
from planning.ground_projection import Intrinsics, body_to_ned
from planning.hazard_evaluator import evaluate, hazards_from_detections
from planning.landing_scorer import score


def _fail(reason: str, t0: float, **extra) -> dict:
    return {"ok": False, "reason": reason, "selected": None,
            "time_ms": round((time.perf_counter() - t0) * 1000, 2), **extra}


def plan(detection: dict, frame_quality: dict, alt_m: float, k: Intrinsics, cfg: dict,
         yaw_deg: float = 0.0, veh_north: float = 0.0, veh_east: float = 0.0,
         tilt_deg: float = 0.0, strategy: str = "scored", seed: int = 0,
         time_budget_s: float | None = None) -> dict:
    t0 = time.perf_counter()
    budget = cfg["time_budget_s"] if time_budget_s is None else time_budget_s
    # -- preconditions: a missing detection is never read as "safe" -------------------
    if detection is None or not detection.get("ok", False):
        return _fail("perception_failed", t0, detail=(detection or {}).get("error", "no result"))
    if not frame_quality or not frame_quality.get("ok", False):
        return _fail("image_quality_insufficient", t0,
                     detail=(frame_quality or {}).get("reasons", "no quality info"))
    if k is None:
        return _fail("no_camera_intrinsics", t0)
    if not (cfg["min_altitude_m"] <= alt_m <= cfg["max_altitude_m"]) or math.isnan(alt_m):
        return _fail("altitude_out_of_range", t0, detail=alt_m)
    if tilt_deg > cfg["max_tilt_deg"]:
        return _fail("vehicle_tilt_too_large", t0, detail=tilt_deg)

    cands = generate(alt_m, k, cfg["grid_step_m"])
    hazards = hazards_from_detections(detection["detections"], alt_m, k, cfg["hazard_margin_m"])
    evaluate(cands, hazards, k, alt_m, cfg)
    for c in cands:
        score(c, k, alt_m, cfg)
    if time.perf_counter() - t0 > budget:
        return _fail("planner_timeout", t0, n_candidates=len(cands))
    valid = [c for c in cands if c.valid]
    counts = {"generated": len(cands), "valid": len(valid), "rejected": len(cands) - len(valid),
              "hazards": len(hazards)}
    reasons: dict = {}
    for c in cands:
        for r in c.reasons:
            reasons[r] = reasons.get(r, 0) + 1
    counts["rejection_reasons"] = reasons

    if strategy == "random_any":
        sel = random.Random(seed).choice(cands)
    elif not valid:
        return _fail("no_valid_landing_site", t0, counts=counts, candidates=cands, hazards=hazards)
    elif strategy == "nearest_valid":
        sel = min(valid, key=lambda c: math.hypot(c.fwd, c.right))
    else:
        sel = max(valid, key=lambda c: c.score)
        if sel.score < cfg["min_score"]:
            return _fail("best_score_below_minimum", t0, counts=counts, candidates=cands,
                         hazards=hazards, best_score=round(sel.score, 3))
    dn, de = body_to_ned(sel.fwd, sel.right, yaw_deg)
    selected = {"u": round(sel.u, 1), "v": round(sel.v, 1), "fwd_m": round(sel.fwd, 2),
                "right_m": round(sel.right, 2), "north_m": round(veh_north + dn, 2),
                "east_m": round(veh_east + de, 2), "score": round(sel.score, 3),
                "clearance_m": None if math.isinf(sel.clearance_m) else round(sel.clearance_m, 2),
                "nearest_hazard": sel.nearest_hazard, "region_radius_m": round(sel.region_radius_m, 2),
                "valid": sel.valid, "reasons": sel.reasons, "terms": sel.terms}
    if time.perf_counter() - t0 > budget:
        return _fail("planner_timeout", t0, counts=counts)
    return {"ok": True, "reason": "selected", "strategy": strategy, "selected": selected,
            "counts": counts, "time_ms": round((time.perf_counter() - t0) * 1000, 2),
            "alt_m": round(alt_m, 2), "yaw_deg": round(yaw_deg, 1),
            "candidates": cands, "hazards": hazards, "selected_candidate": sel}


def public(result: dict) -> dict:
    """JSON-safe copy (drops candidate/hazard objects)."""
    return {k: v for k, v in result.items() if k not in ("candidates", "hazards", "selected_candidate")}


def draw_plan(image: np.ndarray, result: dict, k: Intrinsics, alt_m: float) -> np.ndarray:
    """Hazards + margins, rejected (red) and valid (green, brighter = higher score) candidates,
    selected region (blue circle) and score."""
    out = image.copy()
    for h in result.get("hazards", []):
        x1, y1, x2, y2 = h.bbox
        cv2.rectangle(out, (x1, y1), (x2, y2), (0, 0, 255), 2)
        m = int(h.margin_m * k.fx / alt_m)
        cv2.rectangle(out, (x1 - m, y1 - m), (x2 + m, y2 + m), (0, 140, 255), 1)
        cv2.putText(out, f"{h.class_name} {h.confidence:.2f}", (x1, max(18, y1 - 6)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2)
    cands = result.get("candidates", [])
    vs = [c.score for c in cands if c.valid]
    lo, hi = (min(vs), max(vs)) if vs else (0, 1)
    for c in cands:
        p = (int(c.u), int(c.v))
        if c.valid:
            t = (c.score - lo) / (hi - lo + 1e-9)
            cv2.circle(out, p, 5, (0, int(100 + 155 * t), 0), -1)
        else:
            cv2.circle(out, p, 3, (0, 0, 200), -1)
    s = result.get("selected")
    if s:
        r = int(s["region_radius_m"] * k.fx / alt_m)
        cv2.circle(out, (int(s["u"]), int(s["v"])), r, (255, 80, 0), 3)
        cv2.drawMarker(out, (int(s["u"]), int(s["v"])), (255, 80, 0), cv2.MARKER_CROSS, 25, 3)
        cv2.putText(out, f"selected score {s['score']:.2f}", (int(s["u"]) + r + 5, int(s["v"])),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 80, 0), 2)
    c = result.get("counts", {})
    txt = (f"{'OK' if result.get('ok') else 'FAIL: ' + result.get('reason', '')}  "
           f"cand {c.get('generated', '-')} valid {c.get('valid', '-')} rej {c.get('rejected', '-')}"
           f"  {result.get('time_ms', 0):.1f} ms")
    cv2.rectangle(out, (0, out.shape[0] - 40), (out.shape[1], out.shape[0]), (0, 0, 0), -1)
    cv2.putText(out, txt, (10, out.shape[0] - 12), cv2.FONT_HERSHEY_SIMPLEX, 0.8,
                (0, 255, 0) if result.get("ok") else (0, 0, 255), 2)
    return out


def candidate_dict(c: Candidate) -> dict:
    return {k: v for k, v in asdict(c).items() if k != "terms"}
