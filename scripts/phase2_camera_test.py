#!/usr/bin/env python3
"""Phase 2 acceptance test: downward camera in PX4 SITL + Gazebo. Simulation only.

Needs a running simulator with gz_x500_mono_cam_down (see scripts/run_phase2_test.sh).
Checks, each recorded as PASS/FAIL in experiments/results/phase2/phase2_summary_*.json:
  A normal acquisition on the ground (first frame, FPS, decode errors, camera_info)
  B incorrect image format injected into the live subscriber (must be counted, not crash)
  C acquisition in flight at 10 m: continuous frames, monotonic sim timestamps, saved frames
  D delayed delivery: Gazebo paused 3 s -> STALE detected, resumes -> OK again
  E low-quality frames: black / uniform frame flagged by the quality check; real frames OK
  F camera disconnection: simulator stopped -> STALE, no fresh frame returned
"""
from __future__ import annotations

import argparse
import asyncio
import json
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
from perception.camera.frame import frame_quality  # noqa: E402
from perception.camera.gz_camera import OK, STALE, GzCamera  # noqa: E402
from perception.camera.viewer import draw_overlay  # noqa: E402

RESULTS = []


def check(name: str, ok: bool, **detail) -> bool:
    RESULTS.append({"check": name, "ok": bool(ok), **detail})
    print(f"{'PASS' if ok else 'FAIL'}  {name}  {detail}", flush=True)
    return ok


def gz_pause(world: str, pause: bool) -> bool:
    cmd = ["gz", "service", "-s", f"/world/{world}/control", "--reqtype", "gz.msgs.WorldControl",
           "--reptype", "gz.msgs.Boolean", "--timeout", "3000",
           "--req", f"pause: {'true' if pause else 'false'}"]
    r = subprocess.run(cmd, capture_output=True, text=True, timeout=10)
    return "data: true" in r.stdout


def record(cam: GzCamera, seconds: float):
    """Collect (seq, sim_time, wall_time) of every new frame for some seconds."""
    seen, last = [], None
    t_end = time.time() + seconds
    while time.time() < t_end:
        f = cam.latest()
        if f is not None and f.seq != last:
            seen.append((f.seq, f.sim_time, f.wall_time))
            last = f.seq
        time.sleep(0.002)
    return seen


async def flight_part(cam: GzCamera, cfg: dict, out: Path, alt: float) -> None:
    client = MavsdkClient()
    await client.connect(30)
    await client.wait_health(60)
    t_up = await client.arm_and_takeoff(alt, tolerance=0.5, timeout=40)
    await asyncio.sleep(4)  # settle
    print(f"airborne: {client.state.rel_alt:.2f} m after {t_up:.1f}s", flush=True)
    frames_dir = out / "frames"
    frames_dir.mkdir(parents=True, exist_ok=True)
    seen, saved, quality = [], [], []
    last = None
    t_end = time.time() + 10.0
    t_save = 0.0
    while time.time() < t_end:
        f = cam.latest()
        if f is not None and f.seq != last:
            seen.append((f.seq, f.sim_time, f.wall_time))
            last = f.seq
            if time.time() - t_save >= 1.0:
                stem = f"air_{alt:.0f}m_seq{f.seq}"
                cv2.imwrite(str(frames_dir / f"{stem}.png"), f.image)
                cv2.imwrite(str(frames_dir / f"{stem}_overlay.jpg"),
                            draw_overlay(f.image, cam.stats(), f.sim_time, time.time(), f.wall_time))
                saved.append(f"{stem}.png")
                quality.append(f.quality)
                t_save = time.time()
        await asyncio.sleep(0.002)
    sim_t = [s[1] for s in seen]
    mono = all(b > a for a, b in zip(sim_t, sim_t[1:]))
    rate = (len(seen) - 1) / (seen[-1][2] - seen[0][2]) if len(seen) > 1 else 0
    check("C_flight_acquisition", len(seen) > 100 and mono and len(saved) >= 8,
          altitude_m=round(client.state.rel_alt, 2), frames_10s=len(seen),
          fps=round(rate, 2), sim_timestamps_monotonic=mono, saved=saved,
          sim_span_s=round(sim_t[-1] - sim_t[0], 3) if sim_t else None)
    check("E_real_frames_quality_ok", all(q["ok"] for q in quality), quality=quality[:3])
    t_land = await client.land_and_disarm(90)
    print(f"landed in {t_land:.1f}s", flush=True)
    await client.close()


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--world", default="aerosafe_field")
    ap.add_argument("--alt", type=float, default=10.0)
    a = ap.parse_args()
    cfg = yaml.safe_load(open(ROOT / "configs/camera.yaml"))
    out = ROOT / "experiments/results/phase2"
    out.mkdir(parents=True, exist_ok=True)
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    cam = GzCamera(cfg["image_topic"].format(world=a.world), cfg["info_topic"].format(world=a.world),
                   cfg["stale_after_s"], cfg.get("quality"))
    t_start = time.time()
    if not cam.start():
        check("A_subscribe", False, topic=cam.image_topic)
        return finish(out, stamp, a, t_start, cam)

    # A: normal acquisition on the ground
    f = cam.wait_for_frame(cfg["first_frame_timeout_s"])
    check("A_first_frame", f is not None, topic=cam.image_topic,
          wait_s=round(time.time() - t_start, 2))
    if f is None:
        return finish(out, stamp, a, t_start, cam)
    seen = record(cam, 5.0)
    rate = (len(seen) - 1) / (seen[-1][2] - seen[0][2]) if len(seen) > 1 else 0
    intr = cam.intrinsics
    check("A_ground_acquisition", rate > 10 and cam.stats()["decode_errors"] == 0,
          frames_5s=len(seen), fps=round(rate, 2), resolution=f"{f.width}x{f.height}",
          intrinsics=None if intr is None else vars(intr))
    (out / "frames").mkdir(parents=True, exist_ok=True)
    cv2.imwrite(str(out / "frames" / "ground_view.png"), f.image)

    # B: incorrect format injected into the live subscriber
    from gz.msgs10.image_pb2 import Image
    bad = Image(width=1280, height=960, pixel_format_type=3, data=b"\x00" * 1000)
    weird = Image(width=4, height=4, pixel_format_type=13, data=b"\x00" * 64)
    before = cam.stats()["decode_errors"]
    cam.on_image_msg(bad)
    cam.on_image_msg(weird)
    st = cam.stats()
    time.sleep(0.5)
    check("B_bad_format_rejected", st["decode_errors"] == before + 2 and cam.status() == OK,
          decode_errors=st["decode_errors"], last_error=st["last_error"], status=cam.status())

    # C + E(real): flight
    try:
        asyncio.run(flight_part(cam, cfg, out, a.alt))
    except (FlightError, asyncio.TimeoutError) as exc:
        check("C_flight_acquisition", False, error=str(exc))

    # E: synthetic low-quality frames through the same quality function
    qcfg = cfg.get("quality", {})
    black = frame_quality(np.zeros((960, 1280, 3), np.uint8), **qcfg)
    grey = frame_quality(np.full((960, 1280, 3), 128, np.uint8), **qcfg)
    white = frame_quality(np.full((960, 1280, 3), 255, np.uint8), **qcfg)
    check("E_low_quality_flagged", not black["ok"] and not grey["ok"] and not white["ok"],
          black=black["reasons"], uniform=grey["reasons"], white=white["reasons"])

    # D: delayed delivery (pause the simulation)
    paused = gz_pause(a.world, True)
    time.sleep(3.0)
    st_paused = cam.status()
    fresh_while_paused = cam.latest(max_age_s=cfg["stale_after_s"]) is not None
    resumed = gz_pause(a.world, False)
    f2 = cam.wait_for_frame(10)
    check("D_delay_detected_and_recovered",
          paused and st_paused == STALE and not fresh_while_paused and resumed and f2 is not None,
          pause_ok=paused, status_while_paused=st_paused, resume_ok=resumed,
          recovered=f2 is not None, max_gap_s=cam.stats()["max_gap_s"])

    # F: camera disconnection (stop the whole simulator)
    subprocess.run([str(ROOT / "scripts/sim_stop.sh")], timeout=30)
    time.sleep(cfg["stale_after_s"] + 1.5)
    check("F_disconnect_detected", cam.status() == STALE and cam.wait_for_frame(2) is None,
          status=cam.status())
    return finish(out, stamp, a, t_start, cam)


def finish(out: Path, stamp: str, a, t_start: float, cam: GzCamera) -> int:
    cam.stop()
    ok = bool(RESULTS) and all(r["ok"] for r in RESULTS)
    summary = {"result": "PASS" if ok else "FAIL", "phase": 2, "world": a.world,
               "altitude_m": a.alt, "started": datetime.fromtimestamp(t_start).isoformat(),
               "duration_s": round(time.time() - t_start, 1), "checks": RESULTS,
               "camera_stats": cam.stats()}
    p = out / f"phase2_summary_{stamp}.json"
    p.write_text(json.dumps(summary, indent=2, default=str))
    print(f"\n== Phase 2 result: {summary['result']} ({sum(r['ok'] for r in RESULTS)}/"
          f"{len(RESULTS)} checks) -> {p}")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
