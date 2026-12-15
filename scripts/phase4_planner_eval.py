#!/usr/bin/env python3
"""Phase 4 evaluation on real Gazebo frames saved by the Phase 3 evaluation.

For every raw frame (experiments/results/phase3/raw/<world>_<alt>m_seq<N>.png) the vehicle
pose comes from the Phase 3 JSONL record with the same world/seq. The script runs the
detector and the planner (three strategies) and checks the selected target against the
simulator ground truth. Ground truth includes objects the detector missed:
  true_gap_m = ground distance from the target to the nearest GT object centre
               - object radius - landing region radius
  truly_safe = true_gap_m >= 0 (landing region does not touch any real object)
Also runs the planner on two controlled cases built from those frames:
  * full-coverage synthetic hazard (must report no_valid_landing_site)
  * perception failure (must report perception_failed)
"""
from __future__ import annotations

import glob
import json
import math
import re
import sys
from datetime import datetime
from pathlib import Path

import cv2
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from perception.camera.frame import frame_quality  # noqa: E402
from perception.detection.hazard_detector import HazardDetector  # noqa: E402
from planning.ground_projection import Intrinsics, world_enu_to_ned  # noqa: E402
from planning.landing_selector import draw_plan, plan, public  # noqa: E402

K = Intrinsics(539.9363, 539.9363, 640.0, 480.0, 1280, 960)
OUT = ROOT / "experiments/results/phase4"


def true_gap(sel: dict, objs: list, region_r: float) -> tuple[float, str]:
    best, who = float("inf"), "none"
    for o in objs:
        n, e = world_enu_to_ned(o["x_enu"], o["y_enu"])
        g = math.hypot(sel["north_m"] - n, sel["east_m"] - e) - o["radius_m"] - region_r
        if g < best:
            best, who = g, f"{o['hazard_class']}:{o['id']}"
    return best, who


def main() -> int:
    OUT.mkdir(parents=True, exist_ok=True)
    (OUT / "images").mkdir(exist_ok=True)
    cfg = yaml.safe_load(open(ROOT / "configs/planner.yaml"))
    det = HazardDetector(yaml.safe_load(open(ROOT / "configs/perception.yaml")), ROOT)
    recs = {}
    for p in glob.glob(str(ROOT / "experiments/results/phase3/phase3_detections_*.jsonl")):
        for line in open(p):
            r = json.loads(line)
            recs[(r["world"], r["seq"])] = r
    rows = []
    for img_p in sorted(glob.glob(str(ROOT / "experiments/results/phase3/raw/*.png"))):
        m = re.match(r"(.+)_(\d+)m_seq(\d+)\.png", Path(img_p).name)
        world, seq = m.group(1), int(m.group(3))
        rec = recs.get((world, seq))
        if rec is None:
            continue
        objs = json.load(open(ROOT / f"sim/worlds/{world}.objects.json"))["objects"]
        img = cv2.imread(img_p)
        d = det.detect(img, rec["timestamp"])
        q = frame_quality(img)
        # Geometry from the Gazebo truth pose (recorded in Phase 3), so this measures the
        # detector + planner, not the PX4 EKF offset (~1 m). Falls back to EKF if missing.
        pn, pe = rec.get("true_ned") or rec["veh_ned"]
        alt = rec.get("true_alt") or rec["alt"]
        for strat in ("scored", "nearest_valid", "random_any"):
            r = plan(d, q, alt, K, cfg, yaw_deg=rec["yaw"], veh_north=pn,
                     veh_east=pe, strategy=strat, seed=seq)
            row = {"image": Path(img_p).name, "world": world, "alt": rec["alt"], "strategy": strat,
                   **{k: v for k, v in public(r).items() if k in ("ok", "reason", "time_ms", "counts")},
                   "n_detections": len(d["detections"])}
            if r["ok"]:
                gap, who = true_gap(r["selected"], objs, r["selected"]["region_radius_m"])
                row.update(selected=r["selected"], true_gap_m=round(gap, 2) if objs else None,
                           nearest_gt=who, truly_safe=(gap >= 0) if objs else True)
            rows.append(row)
            if strat == "scored":
                cv2.imwrite(str(OUT / "images" / Path(img_p).name.replace(".png", "_plan.jpg")),
                            draw_plan(img, r, K, alt))
    # controlled cases on the first frame
    cases = []
    if rows:
        img = cv2.imread(sorted(glob.glob(str(ROOT / "experiments/results/phase3/raw/*.png")))[0])
        full = {"ok": True, "detections": [{"class_name": "person", "confidence": 0.9,
                                            "bbox": [0, 0, 1280, 960]}]}
        r1 = plan(full, frame_quality(img), 12, K, cfg)
        cv2.imwrite(str(OUT / "images" / "controlled_full_coverage.jpg"), draw_plan(img, r1, K, 12))
        r2 = plan({"ok": False, "error": "injected", "detections": []}, frame_quality(img), 12, K, cfg)
        cases = [{"case": "full_coverage", "ok": r1["ok"], "reason": r1["reason"],
                  "pass": (not r1["ok"]) and r1["reason"] == "no_valid_landing_site"},
                 {"case": "perception_failure", "ok": r2["ok"], "reason": r2["reason"],
                  "pass": (not r2["ok"]) and r2["reason"] == "perception_failed"}]
    by = {}
    for r in rows:
        b = by.setdefault(r["strategy"], {"frames": 0, "selected": 0, "truly_safe": 0, "unsafe": [],
                                          "time_ms": []})
        b["frames"] += 1
        b["time_ms"].append(r["time_ms"])
        if r["ok"]:
            b["selected"] += 1
            if r.get("truly_safe"):
                b["truly_safe"] += 1
            else:
                b["unsafe"].append({"image": r["image"], "gap": r.get("true_gap_m"),
                                    "nearest_gt": r.get("nearest_gt")})
    for b in by.values():
        t = b.pop("time_ms")
        b["mean_time_ms"] = round(sum(t) / len(t), 2)
        b["safe_rate"] = round(b["truly_safe"] / b["selected"], 3) if b["selected"] else None
    summary = {"phase": 4, "frames": len({r["image"] for r in rows}), "per_strategy": by,
               "controlled_cases": cases, "rows": rows}
    p = OUT / f"phase4_summary_{datetime.now().strftime('%Y%m%d_%H%M%S')}.json"
    p.write_text(json.dumps(summary, indent=1, default=str))
    print(json.dumps({"frames": summary["frames"], "per_strategy": by, "controlled_cases": cases},
                     indent=1))
    print(f"-> {p}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
