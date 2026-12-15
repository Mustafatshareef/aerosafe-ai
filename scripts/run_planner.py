#!/usr/bin/env python3
"""Run detection + landing planning on one saved downward image (Phase 4 tool).

  .venv/bin/python scripts/run_planner.py IMAGE --alt 12 [--yaw 90] [--out plan.jpg]
Altitude must be the real height above ground when the image was taken.
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import cv2
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from perception.camera.frame import frame_quality  # noqa: E402
from perception.detection.hazard_detector import HazardDetector  # noqa: E402
from planning.ground_projection import Intrinsics  # noqa: E402
from planning.landing_selector import draw_plan, plan, public  # noqa: E402

K_SIM = Intrinsics(539.9363, 539.9363, 640.0, 480.0, 1280, 960)  # Phase 2 camera_info


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("image")
    ap.add_argument("--alt", type=float, required=True)
    ap.add_argument("--yaw", type=float, default=0.0)
    ap.add_argument("--strategy", default="scored")
    ap.add_argument("--out", default=None)
    a = ap.parse_args()
    img = cv2.imread(a.image)
    if img is None:
        print(f"cannot read {a.image}")
        return 1
    det = HazardDetector(yaml.safe_load(open(ROOT / "configs/perception.yaml")), ROOT)
    cfg = yaml.safe_load(open(ROOT / "configs/planner.yaml"))
    res = det.detect(img, 0.0)
    r = plan(res, frame_quality(img), a.alt, K_SIM, cfg, yaw_deg=a.yaw, strategy=a.strategy)
    print(json.dumps(public(r), indent=1, default=str))
    out = a.out or str(Path(a.image).with_suffix("")) + "_plan.jpg"
    cv2.imwrite(out, draw_plan(img, r, K_SIM, a.alt))
    print(f"-> {out}")
    return 0 if r["ok"] else 2


if __name__ == "__main__":
    sys.exit(main())
