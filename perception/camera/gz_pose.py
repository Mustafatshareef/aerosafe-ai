"""Ground-truth vehicle pose from Gazebo (/world/<w>/pose/info). EVALUATION ONLY.

The pipeline itself never uses this (it uses PX4 telemetry). It is used to project the
scenario ground truth into images and to measure true landing errors, because the PX4
EKF local position can be offset from the simulator truth by about 1 m.
Converted to the PX4 local NED convention: north = world y, east = world x,
heading = 90 - ENU yaw (degrees).
"""
from __future__ import annotations

import math
import threading
import time
from dataclasses import dataclass
from typing import Optional


@dataclass
class TruePose:
    north: float
    east: float
    alt: float          # model origin height above ground [m]
    heading_deg: float  # NED heading (0 = north, 90 = east)
    tilt_deg: float
    wall_time: float


class GzTruePose:
    def __init__(self, world: str, model: str = "x500_mono_cam_down_0"):
        self.topic = f"/world/{world}/pose/info"
        self.model = model
        self._lock = threading.Lock()
        self._pose: Optional[TruePose] = None
        self._node = None

    def start(self) -> bool:
        from gz.transport13 import Node
        from gz.msgs10.pose_v_pb2 import Pose_V
        self._node = Node()
        return bool(self._node.subscribe(Pose_V, self.topic, self._on_msg))

    def stop(self) -> None:
        if self._node is not None:
            try:
                self._node.unsubscribe(self.topic)
            except Exception:  # noqa: BLE001
                pass
            self._node = None

    def _on_msg(self, msg) -> None:
        for p in msg.pose:
            if p.name == self.model:
                q = p.orientation
                yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
                roll = math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y))
                pitch = math.asin(max(-1.0, min(1.0, 2 * (q.w * q.y - q.z * q.x))))
                tilt = math.degrees(math.acos(max(-1.0, min(1.0, math.cos(roll) * math.cos(pitch)))))
                with self._lock:
                    self._pose = TruePose(p.position.y, p.position.x, p.position.z,
                                          (90.0 - math.degrees(yaw)) % 360.0, tilt, time.time())
                return

    def latest(self, max_age_s: float = 1.0) -> Optional[TruePose]:
        with self._lock:
            p = self._pose
        if p is None or time.time() - p.wall_time > max_age_s:
            return None
        return p
