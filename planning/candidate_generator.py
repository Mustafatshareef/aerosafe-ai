"""Generate candidate landing points on the ground inside the camera footprint."""
from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

from planning.ground_projection import Intrinsics, pixel_to_body


@dataclass
class Candidate:
    fwd: float                 # ground offset from the vehicle, body frame [m]
    right: float
    u: float                   # image coordinates [px]
    v: float
    region_radius_m: float = 0.0
    region_radius_px: float = 0.0
    uncertainty_m: float = 0.0
    clearance_m: float = float("inf")   # free distance beyond region + margin to nearest hazard
    nearest_hazard: str = ""
    score: float = float("nan")
    valid: bool = True
    reasons: list = field(default_factory=list)
    terms: dict = field(default_factory=dict)

    def reject(self, reason: str) -> None:
        self.valid = False
        if reason not in self.reasons:
            self.reasons.append(reason)


def generate(alt_m: float, k: Intrinsics, step_m: float) -> list[Candidate]:
    """Regular ground grid covering the image footprint at altitude alt_m."""
    f_max, r_min = pixel_to_body(0, 0, alt_m, k)
    f_min, r_max = pixel_to_body(k.width, k.height, alt_m, k)
    fs = np.arange(np.ceil(f_min / step_m) * step_m, f_max + 1e-9, step_m)
    rs = np.arange(np.ceil(r_min / step_m) * step_m, r_max + 1e-9, step_m)
    out = []
    for f in fs:
        for r in rs:
            u = k.cx + k.fx * r / alt_m
            v = k.cy - k.fy * f / alt_m
            out.append(Candidate(float(f), float(r), float(u), float(v)))
    return out
