"""Overlay helper for the downward camera viewer (resolution, FPS, timestamp, status)."""
from __future__ import annotations

import time

import cv2
import numpy as np

_COLORS = {"OK": (0, 200, 0), "STALE": (0, 165, 255), "NO_DATA": (0, 0, 255)}


def draw_overlay(image: np.ndarray, stats: dict, sim_time: float, now_wall: float,
                 frame_wall: float) -> np.ndarray:
    """Return a copy of image with a status panel drawn in the top-left corner."""
    out = image.copy()
    status = stats.get("status", "NO_DATA")
    lines = [
        f"status: {status}",
        f"resolution: {stats.get('resolution')}",
        f"fps: {stats.get('fps', 0):.1f}",
        f"sim t: {sim_time:.3f} s  seq {stats.get('last_seq')}",
        f"age: {now_wall - frame_wall:.2f} s",
        f"host: {time.strftime('%H:%M:%S', time.localtime(now_wall))}",
        f"decode errors: {stats.get('decode_errors', 0)}",
    ]
    h = 26 * len(lines) + 12
    cv2.rectangle(out, (0, 0), (430, h), (0, 0, 0), -1)
    for i, txt in enumerate(lines):
        color = _COLORS.get(status, (255, 255, 255)) if i == 0 else (255, 255, 255)
        cv2.putText(out, txt, (10, 28 + 26 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.7, color, 2)
    return out


def blank_status(width: int, height: int, status: str) -> np.ndarray:
    """Placeholder image shown when no frame is available."""
    img = np.zeros((height, width, 3), np.uint8)
    cv2.putText(img, f"camera: {status}", (40, height // 2), cv2.FONT_HERSHEY_SIMPLEX,
                1.5, _COLORS.get(status, (255, 255, 255)), 3)
    return img
