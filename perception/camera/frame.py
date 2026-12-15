"""Frame data type, image decoding and quality checks (no Gazebo dependency).

Kept free of gz imports so that it can be unit-tested offline.
"""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import Optional

import cv2
import numpy as np

# gz.msgs.Image.PixelFormatType values (gz-msgs10) that we can decode
L_INT8 = 1
RGB_INT8 = 3
RGBA_INT8 = 4
BGRA_INT8 = 5
BGR_INT8 = 8
_CHANNELS = {L_INT8: 1, RGB_INT8: 3, RGBA_INT8: 4, BGRA_INT8: 4, BGR_INT8: 3}


class FrameFormatError(ValueError):
    """Raised when an incoming image cannot be decoded (wrong size or format)."""


@dataclass
class Frame:
    """One decoded camera image (OpenCV BGR) with its timestamps."""

    image: np.ndarray          # BGR uint8, shape (H, W, 3)
    sim_time: float            # simulation time from the message header [s]
    wall_time: float           # host time.time() when the message was received [s]
    seq: int                   # frame counter (header 'seq' if present, else local count)
    width: int
    height: int
    quality: dict = field(default_factory=dict)

    def age(self, now_wall: float) -> float:
        """Seconds since this frame was received (host clock)."""
        return now_wall - self.wall_time


def decode_image(width: int, height: int, pixel_format: int, data: bytes,
                 step: int = 0) -> np.ndarray:
    """Convert raw gz image bytes into a BGR uint8 OpenCV image.

    Raises FrameFormatError on unsupported formats, zero size or a data length
    that does not match width/height/step.
    """
    if width <= 0 or height <= 0:
        raise FrameFormatError(f"invalid size {width}x{height}")
    ch = _CHANNELS.get(pixel_format)
    if ch is None:
        raise FrameFormatError(f"unsupported pixel format {pixel_format}")
    row = step if step else width * ch
    if row < width * ch:
        raise FrameFormatError(f"step {row} smaller than width*channels {width * ch}")
    if len(data) != row * height:
        raise FrameFormatError(
            f"data length {len(data)} != step*height {row * height} ({width}x{height}x{ch})")
    buf = np.frombuffer(data, dtype=np.uint8).reshape(height, row)[:, : width * ch]
    img = buf.reshape(height, width, ch)
    if pixel_format == RGB_INT8:
        return cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
    if pixel_format == RGBA_INT8:
        return cv2.cvtColor(img, cv2.COLOR_RGBA2BGR)
    if pixel_format == BGRA_INT8:
        return cv2.cvtColor(img, cv2.COLOR_BGRA2BGR)
    if pixel_format == L_INT8:
        return cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)
    return img.copy()  # BGR_INT8


def frame_quality(image: np.ndarray, min_brightness: float = 15.0,
                  max_brightness: float = 245.0, min_contrast: float = 4.0,
                  min_sharpness: float = 5.0) -> dict:
    """Simple image-quality metrics and an overall 'ok' flag.

    - brightness: mean grey level (too dark / overexposed frames are rejected)
    - contrast: grey-level standard deviation (a blank, uniform frame has ~0)
    - sharpness: variance of the Laplacian (very low = blurred or featureless)
    Thresholds are heuristics for the simulator, set in configs/camera.yaml.
    """
    grey = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    small = cv2.resize(grey, (320, int(320 * grey.shape[0] / grey.shape[1])))
    brightness = float(small.mean())
    contrast = float(small.std())
    sharpness = float(cv2.Laplacian(small, cv2.CV_64F).var())
    reasons = []
    if brightness < min_brightness:
        reasons.append("too_dark")
    if brightness > max_brightness:
        reasons.append("overexposed")
    if contrast < min_contrast:
        reasons.append("low_contrast")
    if sharpness < min_sharpness:
        reasons.append("low_sharpness")
    return {"brightness": round(brightness, 2), "contrast": round(contrast, 2),
            "sharpness": round(sharpness, 2), "ok": not reasons, "reasons": reasons}


def header_stamp(header) -> Optional[float]:
    """Seconds from a gz header stamp, or None if missing."""
    try:
        return header.stamp.sec + header.stamp.nsec * 1e-9
    except AttributeError:
        return None


def header_seq(header) -> Optional[int]:
    """'seq' value from gz header data, or None."""
    try:
        for d in header.data:
            if d.key == "seq" and d.value:
                return int(d.value[0])
    except (AttributeError, ValueError, IndexError):
        pass
    return None
