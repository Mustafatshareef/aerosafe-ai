#!/usr/bin/env python3
"""Phase 3 evaluation: YOLO hazard detection on real Gazebo downward-camera frames.

For each scenario world: start PX4 SITL + Gazebo, take off, fly (offboard) above the
survey point, capture frames at several altitudes, run HazardDetector, match against
ground truth projected from the world file, save annotated images + structured JSONL,
land, stop the simulator. Simulation only.
  .venv/bin/python scripts/phase3_detection_eval.py --worlds as_s02_person as_s03_vehicle
"""
from __future__ import annotations

import argparse
import asyncio
import json
import os
import subprocess
import sys
import time
from datetime import datetime
from pathlib import Path

import cv2
import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from control.mavsdk_client import FlightError, MavsdkClient  # noqa: E402
from perception.camera.gz_camera import GzCamera  # noqa: E402
from perception.camera.gz_pose import GzTruePose  # noqa: E402
from perception.detection.evaluation import match, project_gt, summarize  # noqa: E402
from perception.detection.hazard_detector import HazardDetector, draw_detections  # noqa: E402
from planning.ground_projection import Intrinsics, world_enu_to_ned  # noqa: E402

OUT = ROOT / "experiments/results/phase3"


def sim_env() -> dict:
    env = dict(os.environ)
    env.pop("VIRTUAL_ENV", None)
    env["PATH"] = ":".join(p for p in env["PATH"].split(":") if "/.venv/" not in p)
    return env


def draw_gt(img: np.ndarray, gts: list[dict]) -> np.ndarray:
    for g in gts:
        c = (0, 255, 0) if g["detected"] else (0, 255, 255)
        cv2.drawMarker(img, (int(g["u"]), int(g["v"])), c, cv2.MARKER_CROSS, 30, 3)
        cv2.putText(img, f"GT {g['hazard_class']}", (int(g["u"]) + 8, int(g["v"]) + 24),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, c, 2)
    return img


async def survey(world: str, det: HazardDetector, cam: GzCamera, gt_objs: list, survey_enu,
                 alts: list, n_frames: int, jsonl, img_dir: Path, truth: GzTruePose) -> list[dict]:
    client = MavsdkClient()
    await client.connect(30)
    await client.wait_health(60)
    await client.arm_and_takeoff(alts[0], timeout=40)
    yaw = client.state.yaw_deg
    await client.start_offboard_here()
    sn, se = world_enu_to_ned(*survey_enu)
    records = []
    for alt in alts:
        await client.goto_ned(sn, se, -alt, yaw, tol_xy=0.3, tol_z=0.3, timeout=60)
        await asyncio.sleep(3.0)  # settle, let tilt decay
        last_seq = None
        got = 0
        while got < n_frames:
            f = cam.latest(max_age_s=0.5)
            if f is None or f.seq == last_seq:
                await asyncio.sleep(0.05)
                continue
            last_seq = f.seq
            s = client.state
            k = cam.intrinsics
            kk = Intrinsics(k.fx, k.fy, k.cx, k.cy, k.width, k.height)
            res = det.detect(f.image, f.sim_time)
            tp = truth.latest(0.5)
            if tp is not None:   # simulator truth pose (camera 0.10 m above the model origin)
                gts = project_gt(gt_objs, tp.north, tp.east, tp.alt + 0.10, tp.heading_deg, kk)
            else:
                gts = project_gt(gt_objs, s.north, s.east, s.rel_alt, s.yaw_deg, kk)
            m = match(res["detections"], gts, min_margin_px=0.5 * kk.fx / max(s.rel_alt, 1.0))
            rec = {"world": world, "alt_target": alt, "alt": round(s.rel_alt, 2),
                   "veh_ned": [round(s.north, 2), round(s.east, 2)], "yaw": round(s.yaw_deg, 1),
                   "seq": f.seq, "gt_pose_source": "gazebo_truth" if tp is not None else "px4_ekf",
                   "true_ned": None if tp is None else [round(tp.north, 2), round(tp.east, 2)],
                   "true_alt": None if tp is None else round(tp.alt + 0.10, 2), **{k_: v for k_, v in res.items() if k_ != "detections"},
                   "detections": m["detections"], "ground_truth": m["ground_truth"]}
            jsonl.write(json.dumps(rec) + "\n")
            records.append(rec)
            if got == 0:
                raw_dir = img_dir.parent / "raw"
                raw_dir.mkdir(exist_ok=True)
                cv2.imwrite(str(raw_dir / f"{world}_{alt:.0f}m_seq{f.seq}.png"), f.image)
                vis = draw_gt(draw_detections(f.image, res), m["ground_truth"])
                cv2.imwrite(str(img_dir / f"{world}_{alt:.0f}m_seq{f.seq}.jpg"), vis)
            got += 1
            await asyncio.sleep(0.3)  # spread frames over ~1.5 s
    await client.drone.offboard.stop()
    await client.land_and_disarm(90)
    await client.close()
    return records


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--worlds", nargs="+", default=["as_s02_person", "as_s03_vehicle",
                    "as_s04_trees", "as_s05_buildings", "as_s06_multi"])
    ap.add_argument("--alts", nargs="+", type=float, default=[12.0, 18.0])
    ap.add_argument("--frames", type=int, default=5)
    a = ap.parse_args()
    pcfg = yaml.safe_load(open(ROOT / "configs/perception.yaml"))
    ccfg = yaml.safe_load(open(ROOT / "configs/camera.yaml"))
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    OUT.mkdir(parents=True, exist_ok=True)
    img_dir = OUT / "images"
    img_dir.mkdir(exist_ok=True)
    det = HazardDetector(pcfg, ROOT)
    det.warmup()
    print(f"model {det.model_name} on {det.device}; unsupported plan classes: {det.unsupported}")
    all_recs, runs = [], []
    with open(OUT / f"phase3_detections_{stamp}.jsonl", "w") as jsonl:
        for w in a.worlds:
            meta = json.load(open(ROOT / f"sim/worlds/{w}.objects.json"))
            log = OUT / f"px4_sitl_{stamp}_{w}.log"
            r = subprocess.run([str(ROOT / "scripts/sim_start.sh"), str(log),
                                "gz_x500_mono_cam_down", w], env=sim_env(), timeout=260)
            if r.returncode != 0:
                runs.append({"world": w, "ok": False, "error": "simulator did not boot"})
                continue
            time.sleep(4)
            cam = GzCamera(ccfg["image_topic"].format(world=w), ccfg["info_topic"].format(world=w),
                           ccfg["stale_after_s"], ccfg.get("quality"))
            cam.start()
            truth = GzTruePose(w)
            truth.start()
            try:
                t_w = time.time()
                while time.time() - t_w < 40 and (cam.latest() is None or cam.intrinsics is None):
                    time.sleep(0.2)
                if cam.latest() is None or cam.intrinsics is None:
                    raise FlightError("camera: no frame or camera_info")
                recs = asyncio.run(asyncio.wait_for(survey(
                    w, det, cam, meta["objects"], meta["survey_point_enu"], a.alts, a.frames,
                    jsonl, img_dir, truth), 240))
                all_recs += recs
                runs.append({"world": w, "ok": True, "frames": len(recs)})
            except (FlightError, asyncio.TimeoutError) as exc:
                runs.append({"world": w, "ok": False, "error": str(exc) or type(exc).__name__})
            finally:
                cam.stop()
                truth.stop()
                subprocess.run([str(ROOT / "scripts/sim_stop.sh")], timeout=30)
                time.sleep(2)
            print(runs[-1], flush=True)
    lat = [r["inference_ms"] for r in all_recs if r.get("ok")]
    per_world = {w: summarize([r for r in all_recs if r["world"] == w]) for w in a.worlds}
    per_alt = {str(al): summarize([r for r in all_recs if r["alt_target"] == al]) for al in a.alts}
    summary = {
        "phase": 3, "model": det.model_name, "device": det.device, "imgsz": pcfg["imgsz"],
        "conf_threshold": pcfg["conf_threshold"], "unsupported_classes": det.unsupported,
        "matching": ("point-in-box: GT ground point (projected with the Gazebo truth pose) inside the "
                     "box enlarged by max(25%, 0.5 m); mAP not computed (no annotated boxes)"),
        "runs": runs, "frames": len(all_recs),
        "inference_ms": {"mean": round(float(np.mean(lat)), 2), "p95": round(float(np.percentile(lat, 95)), 2),
                         "max": round(float(np.max(lat)), 2)} if lat else None,
        "fps_model_only": round(1000 / float(np.mean(lat)), 1) if lat else None,
        "per_class_all": summarize(all_recs), "per_world": per_world, "per_altitude": per_alt,
    }
    p = OUT / f"phase3_summary_{stamp}.json"
    p.write_text(json.dumps(summary, indent=2))
    print(json.dumps({k: summary[k] for k in ("runs", "frames", "inference_ms", "per_class_all")}, indent=1))
    print(f"-> {p}")
    return 0 if all(r["ok"] for r in runs) else 1


if __name__ == "__main__":
    sys.exit(main())
