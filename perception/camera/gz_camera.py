"""Downward camera acquisition from Gazebo (gz-transport13 / gz-msgs10).

Subscribes to the simulated camera image and camera_info topics, decodes every
image into an OpenCV BGR frame, timestamps it (simulation time + host receive
time), keeps the latest frame and statistics, and reports a connection status:

    NO_DATA   no frame received yet (or never after start)
    OK        last frame younger than stale_after_s
    STALE     frames stopped arriving for longer than stale_after_s
              (camera disconnected, simulator paused or stopped, delayed delivery)

Decoding errors (wrong size/format) are counted and never crash the callback.
"""
from __future__ import annotations

import threading
import time
from collections import deque
from dataclasses import dataclass
from typing import Callable, Optional

from perception.camera.frame import (Frame, FrameFormatError, decode_image,
                                     frame_quality, header_seq, header_stamp)

NO_DATA, OK, STALE = "NO_DATA", "OK", "STALE"


@dataclass
class CameraIntrinsics:
    """Pinhole intrinsics from camera_info (pixels)."""
    width: int
    height: int
    fx: float
    fy: float
    cx: float
    cy: float


class GzCamera:
    """Thread-safe subscriber for a Gazebo camera topic."""

    def __init__(self, image_topic: str, info_topic: Optional[str] = None,
                 stale_after_s: float = 1.0, quality_cfg: Optional[dict] = None,
                 clock: Callable[[], float] = time.time):
        self.image_topic = image_topic
        self.info_topic = info_topic
        self.stale_after_s = stale_after_s
        self.quality_cfg = quality_cfg or {}
        self._clock = clock
        self._lock = threading.Lock()
        self._latest: Optional[Frame] = None
        self._count = 0
        self._errors = 0
        self._last_error = ""
        self._recv_times: deque = deque(maxlen=60)
        self._max_gap = 0.0
        self.intrinsics: Optional[CameraIntrinsics] = None
        self._node = None

    # ---- gz-transport wiring -------------------------------------------------
    def start(self) -> bool:
        """Subscribe to the topics. Returns False if subscription fails."""
        from gz.transport13 import Node          # system package (see CLAUDE.md)
        from gz.msgs10.image_pb2 import Image
        from gz.msgs10.camera_info_pb2 import CameraInfo
        self._node = Node()
        ok = self._node.subscribe(Image, self.image_topic, self.on_image_msg)
        if ok and self.info_topic:
            ok = self._node.subscribe(CameraInfo, self.info_topic, self.on_info_msg)
        return bool(ok)

    def stop(self) -> None:
        """Unsubscribe from all topics."""
        if self._node is not None:
            for t in (self.image_topic, self.info_topic):
                if t:
                    try:
                        self._node.unsubscribe(t)
                    except Exception:  # noqa: BLE001 - best effort on shutdown
                        pass
            self._node = None

    # ---- callbacks (also used directly by the offline tests) -----------------
    def on_info_msg(self, msg) -> None:
        k = list(msg.intrinsics.k)
        if len(k) == 9 and k[0] > 0:
            self.intrinsics = CameraIntrinsics(msg.width, msg.height, k[0], k[4], k[2], k[5])

    def on_image_msg(self, msg) -> None:
        now = self._clock()
        try:
            img = decode_image(msg.width, msg.height, msg.pixel_format_type, msg.data, msg.step)
        except FrameFormatError as exc:
            with self._lock:
                self._errors += 1
                self._last_error = str(exc)
            return
        q = frame_quality(img, **self.quality_cfg)
        with self._lock:
            self._count += 1
            seq = header_seq(msg.header)
            stamp = header_stamp(msg.header)
            if self._recv_times:
                self._max_gap = max(self._max_gap, now - self._recv_times[-1])
            self._recv_times.append(now)
            self._latest = Frame(img, stamp if stamp is not None else float("nan"), now,
                                 seq if seq is not None else self._count,
                                 msg.width, msg.height, q)

    # ---- queries --------------------------------------------------------------
    def status(self) -> str:
        with self._lock:
            if self._latest is None:
                return NO_DATA
            return OK if self._latest.age(self._clock()) <= self.stale_after_s else STALE

    def latest(self, max_age_s: Optional[float] = None) -> Optional[Frame]:
        """Latest frame, or None if none yet or older than max_age_s."""
        with self._lock:
            f = self._latest
        if f is None:
            return None
        if max_age_s is not None and f.age(self._clock()) > max_age_s:
            return None
        return f

    def fps(self) -> float:
        """Receive rate over the last (up to) 60 frames, host clock."""
        with self._lock:
            t = list(self._recv_times)
        if len(t) < 2 or t[-1] <= t[0]:
            return 0.0
        return (len(t) - 1) / (t[-1] - t[0])

    def stats(self) -> dict:
        with self._lock:
            f = self._latest
            out = {"frames": self._count, "decode_errors": self._errors,
                   "last_error": self._last_error, "max_gap_s": round(self._max_gap, 3)}
        out.update({"status": self.status(), "fps": round(self.fps(), 2),
                    "last_seq": f.seq if f else None,
                    "last_sim_time": f.sim_time if f else None,
                    "resolution": f"{f.width}x{f.height}" if f else None})
        return out

    def wait_for_frame(self, timeout_s: float) -> Optional[Frame]:
        """Block until a fresh frame arrives or timeout; None on timeout."""
        t_end = time.time() + timeout_s
        while time.time() < t_end:
            f = self.latest(max_age_s=self.stale_after_s)
            if f is not None:
                return f
            time.sleep(0.02)
        return None
