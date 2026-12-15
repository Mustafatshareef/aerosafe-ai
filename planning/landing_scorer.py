"""Configurable landing score (master plan §6.4).

Landing Score = w_clear*clearance + w_vis*visibility + w_valid*validity
                - w_unc*uncertainty - w_bound*boundary - w_dist*distance
All terms are normalised to [0, 1]. The weights live in configs/planner.yaml.
The score ranks candidates inside the current image only. It does not claim a
globally safest location.
"""
from __future__ import annotations

import math

from planning.candidate_generator import Candidate
from planning.ground_projection import Intrinsics


def score(c: Candidate, k: Intrinsics, alt_m: float, cfg: dict) -> float:
    w = cfg["weights"]
    clear = 1.0 if math.isinf(c.clearance_m) else max(0.0, min(c.clearance_m, cfg["clearance_cap_m"])) / cfg["clearance_cap_m"]
    edge_px = min(c.u, k.width - c.u, c.v, k.height - c.v) - c.region_radius_px
    vis = max(0.0, min(1.0, edge_px / max(1.0, 2 * c.region_radius_px)))
    boundary = 1.0 - vis
    unc = min(1.0, c.uncertainty_m / cfg["max_uncertainty_m"])
    half_width_m = (k.width / 2) / k.fx * alt_m
    dist = min(1.0, math.hypot(c.fwd, c.right) / half_width_m)
    validity = 1.0 if c.valid else 0.0
    c.terms = {"clearance": round(clear, 3), "visibility": round(vis, 3), "validity": validity,
               "uncertainty": round(unc, 3), "boundary": round(boundary, 3), "distance": round(dist, 3)}
    c.score = (w["clearance"] * clear + w["visibility"] * vis + w["validity"] * validity
               - w["uncertainty"] * unc - w["boundary"] * boundary - w["distance"] * dist)
    return c.score
