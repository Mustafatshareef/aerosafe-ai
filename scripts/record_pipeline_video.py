#!/usr/bin/env python3
"""Record a demonstration video of one emergency-landing run (Phase 6). Simulation only.

Runs scripts/run_full_pipeline.py as a subprocess and, in parallel, records the real
downward-camera stream from Gazebo with the current state-machine state (read from the
run's events JSONL) drawn on each frame. Output: MP4 (640x480, 10 fps).
It records the simulated camera, not the Gazebo GUI.
  .venv/bin/python scripts/record_pipeline_video.py --scenario S13_emergency_in_flight
"""
from __future__ import annotations

import argparse
import glob
import json
import os
import subprocess
import sys
import time
from pathlib import Path

import cv2
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from perception.camera.gz_camera import GzCamera  # noqa: E402


def last_event(phase_dir: Path, since: float) -> dict:
    files = [f for f in glob.glob(str(phase_dir / "*_events.jsonl")) if os.path.getmtime(f) >= since]
    if not files:
        return {}
    try:
        lines = open(max(files, key=os.path.getmtime)).read().strip().splitlines()
        return json.loads(lines[-1]) if lines else {}
    except (OSError, json.JSONDecodeError):
        return {}


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--scenario", default="S13_emergency_in_flight")
    ap.add_argument("--phase-dir", default="phase6")
    ap.add_argument("--out", default=None)
    a = ap.parse_args()
    scen = yaml.safe_load(open(ROOT / "experiments/scenarios/scenarios.yaml"))["scenarios"][a.scenario]
    ccfg = yaml.safe_load(open(ROOT / "configs/camera.yaml"))
    world = scen["world"]
    pdir = ROOT / "experiments/results" / a.phase_dir
    out = Path(a.out or pdir / f"demo_{a.scenario}_{time.strftime('%Y%m%d_%H%M%S')}.mp4")
    t_start = time.time()
    proc = subprocess.Popen([str(ROOT / ".venv/bin/python"), "-u", str(ROOT / "scripts/run_full_pipeline.py"),
                             "--scenario", a.scenario, "--phase-dir", a.phase_dir])
    cam = GzCamera(ccfg["image_topic"].format(world=world), stale_after_s=1.0)
    writer = None
    n = 0
    started_sub = False
    try:
        while proc.poll() is None:
            if not started_sub and time.time() - t_start > 20:   # simulator boot takes ~15 s
                started_sub = cam.start()
            f = cam.latest(max_age_s=0.5) if started_sub else None
            if f is not None:
                if writer is None:
                    writer = cv2.VideoWriter(str(out), cv2.VideoWriter_fourcc(*"mp4v"), 10, (640, 480))
                img = cv2.resize(f.image, (640, 480))
                e = last_event(pdir, t_start)
                cv2.rectangle(img, (0, 0), (640, 58), (0, 0, 0), -1)
                cv2.putText(img, f"{a.scenario}  state: {e.get('state', '-')}", (8, 22),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)
                cv2.putText(img, f"sim t {f.sim_time:7.2f} s  event: {e.get('event', '')}  "
                                 f"pos {e.get('pos_ned', '')}", (8, 48), cv2.FONT_HERSHEY_SIMPLEX,
                            0.45, (255, 255, 255), 1)
                writer.write(img)
                n += 1
            time.sleep(0.1)
    finally:
        cam.stop()
        if writer is not None:
            writer.release()
    print(f"recorded {n} frames ({n / 10:.0f} s) -> {out if n else 'nothing'}; pipeline exit {proc.returncode}")
    return proc.returncode or 0


if __name__ == "__main__":
    sys.exit(main())
