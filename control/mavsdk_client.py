"""Small async MAVSDK client used by Phases 2, 5 and 6 (simulation only).

Every operation has a timeout and raises FlightError with a reason on failure,
so callers can move to a defined failure state instead of hanging.
Local positions are PX4 NED metres relative to the EKF origin (home).
"""
from __future__ import annotations

import asyncio
import math
import time
from dataclasses import dataclass
from typing import Optional

from mavsdk import System
from mavsdk.offboard import OffboardError, PositionNedYaw


class FlightError(RuntimeError):
    """A flight step failed; message says which and why."""


@dataclass
class VehicleState:
    north: float = float("nan")
    east: float = float("nan")
    down: float = float("nan")
    rel_alt: float = float("nan")
    yaw_deg: float = float("nan")
    in_air: Optional[bool] = None
    armed: Optional[bool] = None
    battery_pct: float = float("nan")
    roll_deg: float = float("nan")
    pitch_deg: float = float("nan")
    t_update: float = 0.0       # host time of last position update

    @property
    def tilt_deg(self) -> float:
        return math.degrees(math.acos(max(-1.0, min(1.0, math.cos(math.radians(self.roll_deg))
                                                     * math.cos(math.radians(self.pitch_deg))))))


async def _first(gen, predicate, timeout: float):
    async def _inner():
        async for item in gen:
            if predicate(item):
                return item
    return await asyncio.wait_for(_inner(), timeout)


class MavsdkClient:
    """Thin wrapper around mavsdk.System with telemetry caching."""

    def __init__(self, address: str = "udpin://0.0.0.0:14540", port: int = 50051):
        self.address = address
        self.drone = System(port=port)
        self.state = VehicleState()
        self._tasks: list[asyncio.Task] = []
        # Failure injection (Phase 5/6 tests): when True, position updates are ignored,
        # which looks like a telemetry stop to every consumer. The MAVLink link itself
        # stays up, so commands (hold) still reach PX4.
        self.inject_telemetry_freeze = False

    # ---- connection & telemetry ------------------------------------------------
    async def connect(self, timeout: float = 30.0) -> None:
        await self.drone.connect(system_address=self.address)
        try:
            await _first(self.drone.core.connection_state(), lambda s: s.is_connected, timeout)
        except asyncio.TimeoutError as exc:
            raise FlightError(f"connect: no heartbeat within {timeout}s") from exc
        self._tasks = [asyncio.create_task(c) for c in (
            self._watch_position(), self._watch_in_air(), self._watch_armed(),
            self._watch_heading(), self._watch_battery(), self._watch_attitude())]

    async def close(self) -> None:
        for t in self._tasks:
            t.cancel()
        self._tasks = []

    async def _watch_position(self):
        async for p in self.drone.telemetry.position_velocity_ned():
            if self.inject_telemetry_freeze:
                continue
            s = self.state
            s.north, s.east, s.down = p.position.north_m, p.position.east_m, p.position.down_m
            s.rel_alt = -p.position.down_m
            s.t_update = time.time()

    async def _watch_in_air(self):
        async for v in self.drone.telemetry.in_air():
            self.state.in_air = v

    async def _watch_armed(self):
        async for v in self.drone.telemetry.armed():
            self.state.armed = v

    async def _watch_heading(self):
        async for h in self.drone.telemetry.heading():
            self.state.yaw_deg = h.heading_deg

    async def _watch_attitude(self):
        async for a in self.drone.telemetry.attitude_euler():
            self.state.roll_deg, self.state.pitch_deg = a.roll_deg, a.pitch_deg

    async def _watch_battery(self):
        async for b in self.drone.telemetry.battery():
            self.state.battery_pct = b.remaining_percent * (100.0 if b.remaining_percent <= 1.0 else 1.0)

    def telemetry_age(self) -> float:
        return time.time() - self.state.t_update if self.state.t_update else float("inf")

    async def wait_health(self, timeout: float = 60.0) -> None:
        try:
            await _first(self.drone.telemetry.health(),
                         lambda h: h.is_global_position_ok and h.is_local_position_ok
                         and h.is_home_position_ok, timeout)
        except asyncio.TimeoutError as exc:
            raise FlightError(f"health: position estimate not ready within {timeout}s") from exc

    # ---- basic flight ------------------------------------------------------------
    async def arm_and_takeoff(self, altitude: float, tolerance: float = 0.5,
                              timeout: float = 40.0) -> float:
        """Arm, take off and return the time [s] until altitude-tolerance was reached."""
        await self.drone.action.set_takeoff_altitude(altitude)
        try:
            await self.drone.action.arm()
        except Exception as exc:  # noqa: BLE001 - mavsdk ActionError and friends
            raise FlightError(f"arm: {exc}") from exc
        t0 = time.time()
        await self.drone.action.takeoff()
        while time.time() - t0 < timeout:
            if self.state.rel_alt >= altitude - tolerance:
                return time.time() - t0
            await asyncio.sleep(0.1)
        raise FlightError(f"takeoff: {altitude - tolerance:.1f} m not reached in {timeout}s "
                          f"(alt {self.state.rel_alt:.2f})")

    async def land_and_disarm(self, timeout: float = 90.0) -> float:
        """Land at the current position; return touchdown time [s]. Confirms disarm."""
        t0 = time.time()
        await self.drone.action.land()
        while time.time() - t0 < timeout:
            if self.state.in_air is False:
                break
            await asyncio.sleep(0.2)
        else:
            raise FlightError(f"landing: still in air after {timeout}s")
        t_touch = time.time() - t0
        while time.time() - t0 < timeout + 15:
            if self.state.armed is False:
                return t_touch
            await asyncio.sleep(0.2)
        raise FlightError("landing: touched down but not disarmed")

    async def hold(self) -> None:
        """Switch to PX4 Hold (loiter at current position). Used as safe failure state."""
        try:
            await self.drone.offboard.stop()
        except Exception:  # noqa: BLE001 - offboard may not be active
            pass
        await self.drone.action.hold()

    # ---- offboard position control ------------------------------------------------
    async def start_offboard_here(self) -> None:
        s = self.state
        await self.drone.offboard.set_position_ned(
            PositionNedYaw(s.north, s.east, s.down, s.yaw_deg))
        try:
            await self.drone.offboard.start()
        except OffboardError as exc:
            raise FlightError(f"offboard start: {exc._result.result}") from exc

    async def goto_ned(self, north: float, east: float, down: float, yaw_deg: float,
                       tol_xy: float = 0.5, tol_z: float = 0.5, timeout: float = 60.0,
                       max_telemetry_age: float = 2.0) -> float:
        """Fly to a local NED position in offboard mode; return flight time [s].

        Raises FlightError on timeout or if telemetry stops (communication loss).
        """
        await self.drone.offboard.set_position_ned(PositionNedYaw(north, east, down, yaw_deg))
        t0 = time.time()
        while time.time() - t0 < timeout:
            if self.telemetry_age() > max_telemetry_age:
                raise FlightError(f"navigation: telemetry lost ({self.telemetry_age():.1f}s old)")
            s = self.state
            if math.hypot(s.north - north, s.east - east) <= tol_xy and abs(s.down - down) <= tol_z:
                return time.time() - t0
            await asyncio.sleep(0.1)
        raise FlightError(f"navigation: target not reached in {timeout}s "
                          f"(pos {self.state.north:.1f},{self.state.east:.1f})")
