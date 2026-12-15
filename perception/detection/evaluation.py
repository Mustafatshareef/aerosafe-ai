"""Match YOLO detections to simulator ground truth (Phase 3 evaluation).

Ground truth comes from the scenario world (object positions) projected into the image with
the vehicle pose (planning/ground_projection.py). We only have object *positions*, not
annotated boxes, so the matching rule is point-in-box:
  a detection matches a GT object if the projected GT ground point lies inside the box
  enlarged by `margin` (tall objects such as people lean away from the image centre).
Consequences, stated in the report: precision/recall are point-in-box based; mAP needs
annotated boxes and is NOT computed.
"""
from __future__ import annotations

from planning.ground_projection import Intrinsics, ned_to_pixel, world_enu_to_ned

# GT hazard class -> detector class names that count as a correct detection
COMPATIBLE = {"person": {"person"}, "car": {"car", "truck", "bus"},
              "bicycle": {"bicycle"}, "motorcycle": {"motorcycle"}}


def project_gt(objects: list[dict], veh_n: float, veh_e: float, alt: float, yaw: float,
               k: Intrinsics, border: int = 10) -> list[dict]:
    """GT objects visible in the image with their pixel position."""
    out = []
    for o in objects:
        n, e = world_enu_to_ned(o["x_enu"], o["y_enu"])
        u, v = ned_to_pixel(n, e, alt, yaw, k, veh_n, veh_e)
        if border <= u < k.width - border and border <= v < k.height - border:
            out.append({**o, "u": u, "v": v})
    return out


def _inside(d: dict, u: float, v: float, margin: float, min_px: float = 0.0) -> bool:
    x1, y1, x2, y2 = d["bbox"]
    mx, my = max((x2 - x1) * margin, min_px), max((y2 - y1) * margin, min_px)
    return x1 - mx <= u <= x2 + mx and y1 - my <= v <= y2 + my


def match(dets: list[dict], gts: list[dict], margin: float = 0.25, min_margin_px: float = 0.0) -> dict:
    """Greedy matching by confidence. Returns per-detection and per-GT outcomes."""
    used = set()
    det_out = []
    for d in sorted(dets, key=lambda x: -x["confidence"]):
        best = None
        for i, g in enumerate(gts):
            if i in used or not _inside(d, g["u"], g["v"], margin, min_margin_px):
                continue
            ok_cls = d["class_name"] in COMPATIBLE.get(g["hazard_class"], set())
            if best is None or (ok_cls and not best[1]):
                best = (i, ok_cls)
        if best is None:
            det_out.append({**d, "match": None, "outcome": "FP"})
        else:
            used.add(best[0])
            g = gts[best[0]]
            det_out.append({**d, "match": g["id"],
                            "outcome": "TP" if best[1] else f"other_object({g['hazard_class']})"})
    gt_out = [{"id": g["id"], "hazard_class": g["hazard_class"], "u": round(g["u"]),
               "v": round(g["v"]), "detected": i in used,
               "detected_as": next((d["class_name"] for d in det_out if d["match"] == g["id"]), None)}
              for i, g in enumerate(gts)]
    return {"detections": det_out, "ground_truth": gt_out}


def summarize(records: list[dict]) -> dict:
    """Per-class recall (GT side) and precision (detection side) over many frames."""
    per = {}
    for r in records:
        for g in r["ground_truth"]:
            c = per.setdefault(g["hazard_class"], {"gt": 0, "tp": 0, "detected_any": 0})
            c["gt"] += 1
            if g["detected"]:
                c["detected_any"] += 1
                if g["detected_as"] in COMPATIBLE.get(g["hazard_class"], set()):
                    c["tp"] += 1
        for d in r["detections"]:
            c = per.setdefault(d["class_name"], {"gt": 0, "tp": 0, "detected_any": 0})
            c["det"] = c.get("det", 0) + 1
            c["det_tp"] = c.get("det_tp", 0) + (d["outcome"] == "TP")
            c["det_fp"] = c.get("det_fp", 0) + (d["outcome"] == "FP")
    for c in per.values():
        c["recall"] = round(c["tp"] / c["gt"], 3) if c["gt"] else None
        c["precision"] = round(c["det_tp"] / c["det"], 3) if c.get("det") else None
    return per
