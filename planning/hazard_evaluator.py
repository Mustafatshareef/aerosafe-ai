"""Turn detections into ground hazard areas and check candidates against them.

Each detection box is projected to the ground as if the object lay flat (corners of the
box -> body-frame rectangle). For tall objects the box includes their lean away from the
image centre, so the projected area is larger than the real footprint (conservative).
Because image axes are aligned with the body axes, the rectangle is axis-aligned in
(forward, right) and distances are exact rectangle distances in metres.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

from planning.candidate_generator import Candidate
from planning.ground_projection import Intrinsics, pixel_to_body


@dataclass
class GroundHazard:
    class_name: str
    confidence: float
    f_min: float
    f_max: float
    r_min: float
    r_max: float
    margin_m: float
    bbox: list

    def distance(self, f: float, r: float) -> float:
        """Ground distance from (f, r) to the hazard rectangle (0 if inside)."""
        df = max(self.f_min - f, 0.0, f - self.f_max)
        dr = max(self.r_min - r, 0.0, r - self.r_max)
        return math.hypot(df, dr)


def hazards_from_detections(dets: list[dict], alt_m: float, k: Intrinsics,
                            margins: dict) -> list[GroundHazard]:
    out = []
    for d in dets:
        x1, y1, x2, y2 = d["bbox"]
        f_top, r_left = pixel_to_body(x1, y1, alt_m, k)
        f_bot, r_right = pixel_to_body(x2, y2, alt_m, k)
        base = d["class_name"].split(":")[0]
        margin = margins.get(d["class_name"], margins.get(base, margins["default"])) \
            if base != "other" else margins["default"]
        out.append(GroundHazard(d["class_name"], d["confidence"], min(f_top, f_bot),
                                max(f_top, f_bot), min(r_left, r_right),
                                max(r_left, r_right), margin, d["bbox"]))
    return out


def evaluate(cands: list[Candidate], hazards: list[GroundHazard], k: Intrinsics,
             alt_m: float, cfg: dict) -> None:
    """Fill region size, uncertainty, clearance and rejection reasons in place."""
    border = cfg["image_border_px"]
    for c in cands:
        dist_c = math.hypot(c.fwd, c.right)
        c.uncertainty_m = cfg["position_uncertainty_m"] + cfg["uncertainty_per_m"] * dist_c
        c.region_radius_m = cfg["landing_footprint_radius_m"] + c.uncertainty_m
        c.region_radius_px = c.region_radius_m * k.fx / alt_m
        rp = c.region_radius_px
        if not (border + rp <= c.u <= k.width - border - rp and
                border + rp <= c.v <= k.height - border - rp):
            c.reject("not_observable")       # landing region not fully inside the image
        best = float("inf")
        for h in hazards:
            gap = h.distance(c.fwd, c.right) - c.region_radius_m
            if gap <= 0:
                c.reject(f"overlaps_{h.class_name}")
            elif gap < h.margin_m:
                c.reject(f"too_close_{h.class_name}")
            free = gap - h.margin_m
            if free < best:
                best, c.nearest_hazard = free, h.class_name
        c.clearance_m = best
