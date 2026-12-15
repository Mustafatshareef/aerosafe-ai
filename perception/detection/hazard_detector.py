"""YOLO hazard detection on downward camera frames (Phase 3). Simulation only.

Output format (master plan §5.4), generated from the actual input image:
    {"timestamp": <frame sim time>, "image_width": W, "image_height": H,
     "detections": [{"class_name": "person", "confidence": 0.91,
                     "bbox": [x1, y1, x2, y2], "coco_name": "person", "hazard": True}],
     "inference_ms": 7.9, "model": "yolo11n.pt", "ok": True}
On an inference error the result has ok=False and an 'error' field: callers must
treat that as a perception failure, never as "no hazards".
"""
from __future__ import annotations

import time
from pathlib import Path
from typing import Optional

import cv2
import numpy as np

_COLORS = {"person": (0, 0, 255), "car": (255, 0, 0), "truck": (255, 0, 0), "bus": (255, 0, 0),
           "bicycle": (0, 165, 255), "motorcycle": (0, 165, 255)}


class HazardDetector:
    """Wraps an Ultralytics YOLO model and maps COCO classes to plan hazard classes."""

    def __init__(self, cfg: dict, root: Optional[Path] = None):
        from ultralytics import YOLO
        import torch
        self.cfg = cfg
        path = Path(cfg["model_path"])
        if root is not None and not path.is_absolute():
            path = root / path
        self.model_name = path.name
        self.model = YOLO(str(path))
        dev = cfg.get("device", "auto")
        self.device = ("cuda:0" if torch.cuda.is_available() else "cpu") if dev == "auto" else dev
        self.names = self.model.names
        self.coco_to_hazard = {c: h for h, cs in cfg["hazard_classes"].items() for c in cs}
        missing = [c for c in self.coco_to_hazard if c not in self.names.values()]
        if missing:
            raise ValueError(f"classes not in model: {missing}")
        self.unsupported = [h for h, cs in cfg["hazard_classes"].items() if not cs]

    def warmup(self) -> None:
        self.model.predict(np.zeros((480, 640, 3), np.uint8), device=self.device, verbose=False)

    def detect(self, image: np.ndarray, timestamp: float) -> dict:
        h, w = image.shape[:2]
        base = {"timestamp": timestamp, "image_width": w, "image_height": h,
                "model": self.model_name, "detections": []}
        t0 = time.perf_counter()
        try:
            r = self.model.predict(image, conf=min(self.cfg["conf_threshold"],
                                                   self.cfg.get("other_conf_threshold", 1.0)),
                                   iou=self.cfg.get("iou_threshold", 0.5),
                                   imgsz=self.cfg.get("imgsz", 640), device=self.device,
                                   verbose=False)[0]
        except Exception as exc:  # noqa: BLE001 - any inference failure is reported
            return {**base, "ok": False, "error": f"{type(exc).__name__}: {exc}",
                    "inference_ms": round((time.perf_counter() - t0) * 1000, 2)}
        dt = (time.perf_counter() - t0) * 1000
        dets = []
        for xyxy, cls, conf in zip(r.boxes.xyxy.cpu().numpy(), r.boxes.cls.cpu().numpy(),
                                   r.boxes.conf.cpu().numpy()):
            coco = self.names[int(cls)]
            conf = float(conf)
            if coco in self.coco_to_hazard:
                if conf < self.cfg["conf_threshold"]:
                    continue
                name = self.coco_to_hazard[coco]
            elif self.cfg.get("keep_other_classes", True):
                if conf < self.cfg.get("other_conf_threshold", 0.25):
                    continue
                name = f"other:{coco}"
            else:
                continue
            dets.append({"class_name": name, "confidence": round(conf, 3),
                         "bbox": [int(round(v)) for v in xyxy], "coco_name": coco, "hazard": True})
        return {**base, "detections": dets, "inference_ms": round(dt, 2), "ok": True}


def draw_detections(image: np.ndarray, result: dict) -> np.ndarray:
    """Draw boxes and 'class conf' labels on a copy of the image."""
    out = image.copy()
    for d in result.get("detections", []):
        x1, y1, x2, y2 = d["bbox"]
        c = _COLORS.get(d["class_name"], (200, 0, 200))
        cv2.rectangle(out, (x1, y1), (x2, y2), c, 3)
        cv2.putText(out, f"{d['class_name']} {d['confidence']:.2f}", (x1, max(20, y1 - 6)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, c, 2)
    if not result.get("ok", True):
        cv2.putText(out, f"PERCEPTION FAILURE: {result.get('error', '')[:60]}", (10, 40),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 0, 255), 3)
    return out
