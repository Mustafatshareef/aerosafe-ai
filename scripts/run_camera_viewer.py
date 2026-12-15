#!/usr/bin/env python3
"""Real-time downward camera viewer (Phase 2). Simulation only.

Shows the latest frame with resolution, FPS, timestamps and connection status.
Keys: q quit, s save current frame.
  python scripts/run_camera_viewer.py [--world aerosafe_field] [--headless --duration 10]
With --headless (no window) it saves an overlay snapshot every --save-every seconds.
"""
from __future__ import annotations

import argparse
import sys
import time
from pathlib import Path

import cv2
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from perception.camera.gz_camera import GzCamera  # noqa: E402
from perception.camera.viewer import blank_status, draw_overlay  # noqa: E402


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--config", default=str(ROOT / "configs/camera.yaml"))
    ap.add_argument("--world", default=None)
    ap.add_argument("--headless", action="store_true")
    ap.add_argument("--duration", type=float, default=0.0, help="seconds, 0 = until q")
    ap.add_argument("--save-every", type=float, default=2.0)
    ap.add_argument("--out", default=None)
    a = ap.parse_args()

    cfg = yaml.safe_load(open(a.config))
    world = a.world or cfg["world"]
    cam = GzCamera(cfg["image_topic"].format(world=world), cfg["info_topic"].format(world=world),
                   cfg["stale_after_s"], cfg.get("quality"))
    if not cam.start():
        print("ERROR: could not subscribe (is the simulator running?)")
        return 1
    out = Path(a.out or ROOT / cfg["save_dir"] / "viewer")
    out.mkdir(parents=True, exist_ok=True)
    print(f"subscribed: {cam.image_topic}")
    t0, t_save = time.time(), 0.0
    view, shown = None, 0
    try:
        while not a.duration or time.time() - t0 < a.duration:
            f = cam.latest()
            st = cam.stats()
            now = time.time()
            view = (draw_overlay(f.image, st, f.sim_time, now, f.wall_time) if f
                    else blank_status(1280, 960, st["status"]))
            if a.headless:
                if now - t_save >= a.save_every:
                    p = out / f"viewer_{time.strftime('%H%M%S')}_{st['last_seq']}.jpg"
                    cv2.imwrite(str(p), view)
                    print(f"{st}  -> {p.name}")
                    t_save = now
                time.sleep(0.05)
            else:
                cv2.imshow("AeroSafe downward camera", cv2.resize(view, (960, 720)))
                shown += 1
                k = cv2.waitKey(15) & 0xFF
                if k == ord("q"):
                    break
                if k == ord("s") and f:
                    cv2.imwrite(str(out / f"frame_{f.seq}.png"), f.image)
    finally:
        cam.stop()
        cv2.destroyAllWindows()
    if not a.headless and view is not None:
        p = out / f"viewer_window_last_{time.strftime('%H%M%S')}.jpg"
        cv2.imwrite(str(p), view)
        print(f"window mode: {shown} frames shown, last view saved to {p}; stats {cam.stats()}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
