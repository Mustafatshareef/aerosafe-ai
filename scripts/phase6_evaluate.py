#!/usr/bin/env python3
"""Phase 6: aggregate measured results into CSV + Markdown tables (no new measurements).

Reads:
  experiments/results/phase6/*_summary.json     (scenario runs from run_full_pipeline.py)
  experiments/results/phase5/*_summary.json
  experiments/results/phase3/phase3_summary_*.json (latest)
  experiments/results/phase4/phase4_summary_*.json (latest)
Writes experiments/metrics/: scenario_runs.csv, metrics.md
Every number written here comes from those files.
"""
from __future__ import annotations

import csv
import glob
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
MET = ROOT / "experiments/metrics"

EXPECTED = {  # scenario -> expected outcome (state) for "failure handling success"
    "S01_empty": "LANDED", "S02_person": "LANDED", "S03_vehicle": "LANDED", "S04_trees": "LANDED",
    "S05_buildings": "LANDED", "S06_multi_hazard": "LANDED", "S07_multi_region": "LANDED",
    "S08_no_valid": "PLANNING_FAILURE", "S09_camera_failure": "PERCEPTION_FAILURE",
    "S10_yolo_failure": "PERCEPTION_FAILURE", "S11_planner_failure": "PLANNING_FAILURE",
    "S12_comm_interruption": "COMMUNICATION_FAILURE", "S13_emergency_in_flight": "LANDED",
    "S14_target_invalid": "LANDED",
}


def truth_check(r: dict, summary_path: str) -> dict:
    """Evaluation only: was a LANDED outcome physically safe according to the simulator truth?
    safe = vehicle on the ground (true alt < 0.3 m) and touchdown outside every object radius,
    including a person injected at run time (S14)."""
    t = r.get("truth_at_end") or {}
    if r.get("final_state") not in ("LANDED", "LANDING_FAILURE") or not t.get("available") \
            or (r.get("metrics") or {}).get("landing_error_m") is None:
        return {"truly_safe_landing": None}
    FOOT = 0.6   # vehicle footprint radius (configs/planner.yaml landing_footprint_radius_m)
    MARGIN = {"person": 3.0, "car": 2.0, "tree": 3.0, "building": 3.0}
    gaps = []    # (gap from vehicle edge to object edge, class)
    if t.get("gap_to_nearest_object_m") is not None:
        cls = str(t.get("nearest_object", "")).split("_")[0]
        gaps.append((t["gap_to_nearest_object_m"] - FOOT, cls))
    ev_p = summary_path.replace("_summary.json", "_events.jsonl")
    try:
        ev = [json.loads(x) for x in open(ev_p)]
        inj = [e for e in ev if e.get("event") == "injected" and "person" in str(e.get("what"))]
        tv = [e for e in ev if e.get("event") == "target_valid"]
        if inj and tv:   # the person was spawned at the first selected target (radius 0.4 m)
            n, e_ = t["true_ned"]
            gaps.append((((n - tv[0]["north_m"]) ** 2 + (e_ - tv[0]["east_m"]) ** 2) ** 0.5 - 0.4 - FOOT,
                         "person"))
    except OSError:
        pass
    on_ground = t.get("true_alt") is not None and t["true_alt"] < 0.3
    g = min(gaps) if gaps else None
    margin_ok = all(gap >= MARGIN.get(c, 1.5) for gap, c in gaps)
    # Touching down far from the target means something pushed the vehicle during descent
    # (in S14 run 2 it descended onto an undetected person and was knocked 8.7 m away).
    err = (r.get("metrics") or {}).get("landing_error_m")
    far = err is not None and err > 2.0
    if far:
        on_ground = False if g is None else on_ground
        margin_ok = False
    return {"touchdown_far_from_target": far,"true_alt_m": t.get("true_alt"), "true_gap_m": None if g is None else round(g[0], 2),
            "nearest_class": None if g is None else g[1],
            "truly_safe_landing": bool(on_ground and not far and (g is None or g[0] >= 0)),
            "class_margin_respected": bool(on_ground and margin_ok)}


def latest(pattern: str):
    files = sorted(glob.glob(str(ROOT / pattern)))
    return json.load(open(files[-1])) if files else None, (files[-1] if files else None)


def main() -> int:
    MET.mkdir(parents=True, exist_ok=True)
    runs = []
    for p in sorted(glob.glob(str(ROOT / "experiments/results/phase6/*_summary.json"))):
        r = json.load(open(p))
        if "scenario" not in r:
            continue
        m = r.get("metrics", {}) or {}
        res = r.get("resources", {}) or {}
        exp = EXPECTED.get(r["scenario"])
        runs.append({
            "run_id": r.get("run_id"), "scenario": r["scenario"], "source": Path(p).parent.name,
            "final_state": r.get("final_state"), "reason": r.get("reason"),
            "expected": exp, "as_expected": r.get("final_state") == exp,
            "replans": r.get("replans"),
            "emergency_detection_delay_s": m.get("emergency_detection_delay_s"),
            "emergency_to_selection_s": m.get("emergency_to_selection_s"),
            "planning_ms": m.get("planning_ms"), "navigation_s": m.get("navigation_s"),
            "landing_s": m.get("landing_s"), "landing_error_m": m.get("landing_error_m"),
            "emergency_to_landed_s": m.get("emergency_to_landed_s"), "total_s": m.get("total_s"),
            "cpu_pct_mean": (res.get("cpu_pct_system") or {}).get("mean"),
            "ram_used_gb_max": (res.get("ram_used_gb") or {}).get("max"),
            "gpu_mem_reserved_mb_max": (res.get("gpu_mem_reserved_mb") or {}).get("max"),
            "started": r.get("started"), "ended": r.get("ended"), **truth_check(r, p)})
    if runs:
        with open(MET / "scenario_runs.csv", "w", newline="") as f:
            keys = list(dict.fromkeys(k for r in runs for k in r))
            w = csv.DictWriter(f, fieldnames=keys)
            w.writeheader()
            w.writerows(runs)
    p3, p3f = latest("experiments/results/phase3/phase3_summary_*.json")
    p4, p4f = latest("experiments/results/phase4/phase4_summary_*.json")

    L = ["# AeroSafe AI — measured results (simulation only)", "",
         "Generated by `scripts/phase6_evaluate.py` from the files named below. "
         "No number here is estimated or typed by hand.", ""]
    if p3:
        L += [f"## Perception (YOLO11n COCO, source `{Path(p3f).name}`)", "",
              f"Frames: {p3['frames']}, device {p3['device']}, imgsz {p3['imgsz']}, conf {p3['conf_threshold']}. "
              f"Inference mean {p3['inference_ms']['mean']} ms, p95 {p3['inference_ms']['p95']} ms "
              f"(model-only {p3['fps_model_only']} FPS). Matching: {p3['matching']}.", "",
              "| GT class | GT instances | detected as correct class | recall | other detection on it |",
              "|---|---|---|---|---|"]
        for c, v in p3["per_class_all"].items():
            if v.get("gt"):
                L.append(f"| {c} | {v['gt']} | {v['tp']} | {v['recall']} | {v['detected_any'] - v['tp']} |")
        L += ["", "| Detector class | detections | TP | FP (no object) | precision |", "|---|---|---|---|---|"]
        for c, v in p3["per_class_all"].items():
            if v.get("det"):
                L.append(f"| {c} | {v['det']} | {v.get('det_tp', 0)} | {v.get('det_fp', 0)} | {v['precision']} |")
        L += ["", "Per altitude (recall person / car):", ""]
        for alt, pc in p3["per_altitude"].items():
            L.append(f"- {alt} m: person {pc.get('person', {}).get('recall')}, car {pc.get('car', {}).get('recall')}")
        L.append("")
    if p4:
        L += [f"## Planning on real frames (source `{Path(p4f).name}`)", "",
              "| strategy | frames | target selected | truly safe (GT) | safe rate | mean plan time ms |",
              "|---|---|---|---|---|---|"]
        for s, v in p4["per_strategy"].items():
            L.append(f"| {s} | {v['frames']} | {v['selected']} | {v['truly_safe']} | {v['safe_rate']} | {v['mean_time_ms']} |")
        L += ["", "Controlled cases: " + ", ".join(f"{c['case']} → {c['reason']} ({'PASS' if c['pass'] else 'FAIL'})"
                                                  for c in p4["controlled_cases"]), ""]
    if runs:
        L += ["## Scenario runs (PX4 SITL + Gazebo)", "",
              "`truly safe` uses the Gazebo truth pose after the run: vehicle on the ground (< 0.3 m) "
              "and touchdown outside every object radius (incl. the person injected in S14).", "",
              "`true gap` = distance from the vehicle edge (0.6 m) to the nearest object edge; "
              "`margin` = that gap is at least the planner's class margin (person 3 m, car 2 m, tree/building 3 m). "
              "A touchdown more than 2 m from the target is counted as unsafe (vehicle was pushed during descent, "
              "e.g. S14 run 2 descended onto an undetected person).", "",
              "| scenario | final state | expected state | reached | reason | truly safe | margin | true alt m | true gap m (class) | emerg→select s | nav s | landing err m (EKF) | emerg→landed s |",
              "|---|---|---|---|---|---|---|---|---|---|---|---|---|"]
        for r in runs:
            ts = r.get("truly_safe_landing")
            L.append(f"| {r['scenario']} | {r['final_state']} | {r['expected']} | {'yes' if r['as_expected'] else 'NO'} | "
                     f"{r['reason']} | {'-' if ts is None else ('yes' if ts else '**NO**')} | "
                     f"{'-' if ts is None else ('yes' if r.get('class_margin_respected') else '**NO**')} | {r.get('true_alt_m', '-')} | "
                     f"{r.get('true_gap_m', '-')} ({r.get('nearest_class', '-')}) | {r['emergency_to_selection_s']} | {r['navigation_s']} | "
                     f"{r['landing_error_m']} | {r['emergency_to_landed_s']} |")
        landed = [r for r in runs if r.get("landing_error_m") is not None]
        should = [r for r in runs if r["expected"] == "LANDED"]
        fails = [r for r in runs if r["expected"] and r["expected"] != "LANDED"]
        L += ["", f"- Landing scenario runs: {len(should)}", f"- LANDED state reached (scenarios expected to land): "
                  f"{sum(r['final_state'] == 'LANDED' for r in should)}/{len(should)}",
              f"- **Truly safe landings** (simulator truth): "
              f"{sum(bool(r.get('truly_safe_landing')) for r in should)}/{len(should)}",
              f"- Touchdowns flagged by the system itself as LANDING_FAILURE (check added 17:30, after the first runs): "
              f"{sum(r['final_state'] == 'LANDING_FAILURE' for r in should)}",
              f"- Landings that also kept the class margin (simulator truth): "
              f"{sum(bool(r.get('class_margin_respected')) for r in should)}/{len(should)}",
              f"- Failure handling success rate (expected failure state reached): "
              f"{sum(r['as_expected'] for r in fails)}/{len(fails)}"]
        errs = [r["landing_error_m"] for r in landed if r["landing_error_m"] is not None]
        if errs:
            L.append(f"- Landing position error (target vs touchdown, PX4 local position): mean "
                     f"{sum(errs) / len(errs):.2f} m, max {max(errs):.2f} m over {len(errs)} landings")
        cpu = [r["cpu_pct_mean"] for r in runs if r["cpu_pct_mean"] is not None]
        if cpu:
            L.append(f"- System CPU (mean over runs): {sum(cpu) / len(cpu):.1f} %; "
                     f"GPU memory reserved by the pipeline process (max): "
                     f"{max((r['gpu_mem_reserved_mb_max'] or 0) for r in runs)} MB")
        L.append("")
    (MET / "metrics.md").write_text("\n".join(L))
    print("\n".join(L))
    return 0


if __name__ == "__main__":
    sys.exit(main())
