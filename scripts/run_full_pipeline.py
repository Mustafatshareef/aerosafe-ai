#!/usr/bin/env python3
"""Run one emergency-landing scenario end to end in PX4 SITL + Gazebo (Phase 5/6).

  .venv/bin/python scripts/run_full_pipeline.py --scenario S13_emergency_in_flight
Starts the simulator with the scenario world, runs the state machine
(control/landing_controller.py), writes events JSONL + images + a run summary to
experiments/results/<phase>/, and always stops the simulator. Simulation only.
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

import psutil
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from control.landing_controller import EmergencyLandingPipeline  # noqa: E402
from control.mavsdk_client import MavsdkClient  # noqa: E402
from perception.camera.gz_camera import GzCamera  # noqa: E402
from perception.camera.gz_pose import GzTruePose  # noqa: E402
from perception.detection.hazard_detector import HazardDetector  # noqa: E402
from planning.ground_projection import ned_to_world_enu, world_enu_to_ned  # noqa: E402


def true_touchdown(truth: GzTruePose, world: str) -> dict:
    """Evaluation only: simulator-truth vehicle position and its gap to every GT object."""
    tp = truth.latest(2.0)
    if tp is None:
        return {"available": False}
    objs = json.load(open(ROOT / f"sim/worlds/{world}.objects.json"))["objects"]
    gaps = []
    for o in objs:
        n, e = world_enu_to_ned(o["x_enu"], o["y_enu"])
        gaps.append((((tp.north - n) ** 2 + (tp.east - e) ** 2) ** 0.5 - o["radius_m"], o["id"]))
    g = min(gaps) if gaps else (None, None)
    return {"available": True, "true_ned": [round(tp.north, 2), round(tp.east, 2)],
            "true_alt": round(tp.alt, 2), "nearest_object": g[1],
            "gap_to_nearest_object_m": None if g[0] is None else round(g[0], 2)}


def sim_env() -> dict:
    env = dict(os.environ)
    env.pop("VIRTUAL_ENV", None)
    env["PATH"] = ":".join(p for p in env["PATH"].split(":") if "/.venv/" not in p)
    return env


def make_spawner(world: str):
    def spawn(north: float, east: float) -> bool:
        x, y = ned_to_world_enu(north, east)
        sdf = ("<sdf version='1.9'><include><uri>https://fuel.gazebosim.org/1.0/OpenRobotics/"
               f"models/Standing person</uri><pose>{x} {y} 0 0 0 0</pose></include></sdf>")
        req = f'name: "injected_person", allow_renaming: true, sdf: "{sdf}"'
        r = subprocess.run(["gz", "service", "-s", f"/world/{world}/create", "--reqtype",
                            "gz.msgs.EntityFactory", "--reptype", "gz.msgs.Boolean", "--timeout",
                            "5000", "--req", req], capture_output=True, text=True, timeout=15)
        return "data: true" in r.stdout
    return spawn


class ResourceSampler:
    """CPU / RAM / GPU memory samples during a run (psutil + torch.cuda)."""

    def __init__(self):
        self.samples = []

    async def run(self):
        import torch
        proc = psutil.Process()
        psutil.cpu_percent(None)
        while True:
            await asyncio.sleep(1.0)
            s = {"cpu_pct_system": psutil.cpu_percent(None),
                 "ram_used_gb": round(psutil.virtual_memory().used / 1e9, 2),
                 "proc_rss_mb": round(proc.memory_info().rss / 1e6, 1)}
            if torch.cuda.is_available():
                s["gpu_mem_alloc_mb"] = round(torch.cuda.memory_allocated() / 1e6, 1)
                s["gpu_mem_reserved_mb"] = round(torch.cuda.memory_reserved() / 1e6, 1)
            self.samples.append(s)

    def summary(self) -> dict:
        if not self.samples:
            return {}
        keys = self.samples[0].keys()
        return {k: {"mean": round(sum(x[k] for x in self.samples) / len(self.samples), 1),
                    "max": max(x[k] for x in self.samples)} for k in keys}


async def run_pipeline(p: EmergencyLandingPipeline, sampler: ResourceSampler) -> dict:
    t = asyncio.create_task(sampler.run())
    try:
        return await p.run()
    finally:
        t.cancel()
        await p.c.close()


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--scenario", default="S13_emergency_in_flight")
    ap.add_argument("--phase-dir", default="phase5")
    ap.add_argument("--trigger", default=None, help="override configs/emergency.yaml trigger")
    a = ap.parse_args()
    scen = yaml.safe_load(open(ROOT / "experiments/scenarios/scenarios.yaml"))["scenarios"][a.scenario]
    world, inject = scen["world"], scen.get("inject", "none")
    ecfg = yaml.safe_load(open(ROOT / "configs/emergency.yaml"))
    if a.trigger:
        ecfg["trigger"] = a.trigger
    pcfg = yaml.safe_load(open(ROOT / "configs/planner.yaml"))
    ccfg = yaml.safe_load(open(ROOT / "configs/camera.yaml"))
    out = ROOT / "experiments/results" / a.phase_dir
    out.mkdir(parents=True, exist_ok=True)
    run_id = f"{a.scenario}_{datetime.now().strftime('%Y%m%d_%H%M%S')}"
    started = datetime.now().isoformat()
    det = HazardDetector(yaml.safe_load(open(ROOT / "configs/perception.yaml")), ROOT)
    det.warmup()
    r = subprocess.run([str(ROOT / "scripts/sim_start.sh"), str(out / f"px4_sitl_{run_id}.log"),
                        "gz_x500_mono_cam_down", world], env=sim_env(), timeout=260)
    if r.returncode != 0:
        res = {"run_id": run_id, "ok": False, "reason": "simulator_did_not_boot"}
    else:
        time.sleep(4)
        cam = GzCamera(ccfg["image_topic"].format(world=world), ccfg["info_topic"].format(world=world),
                       ccfg["stale_after_s"], ccfg.get("quality"))
        cam.start()
        truth = GzTruePose(world)
        truth.start()
        t_w = time.time()   # heavy worlds: the first rendered frame can take > 15 s
        while time.time() - t_w < 40 and (cam.latest() is None or cam.intrinsics is None):
            time.sleep(0.2)
        pipe = EmergencyLandingPipeline(MavsdkClient(), cam, det, pcfg, ecfg, out, run_id, inject,
                                        world, make_spawner(world))
        sampler = ResourceSampler()
        try:
            res = asyncio.run(asyncio.wait_for(run_pipeline(pipe, sampler), 360))
        except asyncio.TimeoutError:
            res = {"run_id": run_id, "ok": False, "reason": "experiment_timeout_360s",
                   "final_state": pipe.state.value}
        res["resources"] = sampler.summary()
        res["truth_at_end"] = true_touchdown(truth, world)
        truth.stop()
        res["camera_stats"] = cam.stats()
        cam.stop()
        subprocess.run([str(ROOT / "scripts/sim_stop.sh")], timeout=30)
    res.update(scenario=a.scenario, description=scen["description"], started=started,
               ended=datetime.now().isoformat(), trigger=ecfg["trigger"],
               model=det.model_name, versions={"px4": "v1.18.0-beta1 (SITL)", "gazebo": "Harmonic 8.16",
                                               "mavsdk": "3.17.4", "ultralytics": __import__("ultralytics").__version__})
    p = out / f"{run_id}_summary.json"
    p.write_text(json.dumps(res, indent=1, default=str))
    print(json.dumps({k: res.get(k) for k in ("run_id", "ok", "final_state", "reason", "metrics", "replans")},
                     indent=1, default=str))
    print(f"-> {p}")
    return 0 if res.get("ok") else 1


if __name__ == "__main__":
    sys.exit(main())
