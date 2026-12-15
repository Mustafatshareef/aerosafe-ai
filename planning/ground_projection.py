"""Pixel <-> ground-plane mapping for the downward camera (simulation only).

Assumptions (documented in planning/README.md):
  * flat ground at height 0 (true in the AeroSafe test worlds);
  * camera optical axis points straight down (nadir). Small roll/pitch while hovering is
    ignored: at 10 m, 2 deg of tilt shifts the ground point by about 0.35 m. This is
    covered by the position-uncertainty margin in configs/planner.yaml;
  * pinhole model from camera_info, no distortion (the Gazebo camera has none);
  * image up = vehicle forward, image right = vehicle right (verified in Phase 2).

Frames: PX4 local NED (north, east, down) with yaw = heading in degrees (0 = north,
90 = east). Gazebo world ENU: x = east, y = north, so north = y_world, east = x_world.
"""
from __future__ import annotations

import math
from dataclasses import dataclass


@dataclass
class Intrinsics:
    fx: float
    fy: float
    cx: float
    cy: float
    width: int
    height: int


def pixel_to_body(u: float, v: float, height_m: float, k: Intrinsics) -> tuple[float, float]:
    """Ground offset (forward, right) in metres of pixel (u, v) seen from height_m."""
    if height_m <= 0:
        raise ValueError("height must be > 0")
    return (-(v - k.cy) / k.fy * height_m, (u - k.cx) / k.fx * height_m)


def body_to_ned(fwd: float, right: float, yaw_deg: float) -> tuple[float, float]:
    """Rotate a body (forward, right) offset into (d_north, d_east)."""
    y = math.radians(yaw_deg)
    return (fwd * math.cos(y) - right * math.sin(y), fwd * math.sin(y) + right * math.cos(y))


def ned_to_body(d_north: float, d_east: float, yaw_deg: float) -> tuple[float, float]:
    y = math.radians(yaw_deg)
    return (d_north * math.cos(y) + d_east * math.sin(y), -d_north * math.sin(y) + d_east * math.cos(y))


def pixel_to_ned(u: float, v: float, height_m: float, yaw_deg: float, k: Intrinsics,
                 veh_north: float = 0.0, veh_east: float = 0.0) -> tuple[float, float]:
    """Absolute local NED ground point (north, east) of a pixel."""
    f, r = pixel_to_body(u, v, height_m, k)
    dn, de = body_to_ned(f, r, yaw_deg)
    return veh_north + dn, veh_east + de


def ned_to_pixel(north: float, east: float, height_m: float, yaw_deg: float, k: Intrinsics,
                 veh_north: float = 0.0, veh_east: float = 0.0) -> tuple[float, float]:
    """Pixel (u, v) where the ground point (north, east) appears."""
    f, r = ned_to_body(north - veh_north, east - veh_east, yaw_deg)
    return k.cx + k.fx * r / height_m, k.cy - k.fy * f / height_m


def metres_per_pixel(height_m: float, k: Intrinsics) -> float:
    """Ground sampling distance at the image centre (m/px)."""
    return height_m / k.fx


def world_enu_to_ned(x: float, y: float) -> tuple[float, float]:
    """Gazebo world (x east, y north) -> local NED (north, east), origin at the spawn point."""
    return y, x


def ned_to_world_enu(north: float, east: float) -> tuple[float, float]:
    return east, north
