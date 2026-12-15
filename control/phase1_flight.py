#!/usr/bin/env python3
"""AeroSafe AI - Phase 1 scripted flight (SIMULATION ONLY).

Sequence: connect -> health/position checks -> arm -> takeoff -> hover (altitude
checked the whole time) -> land -> confirm landed AND disarmed.

Every step is timed and written to a JSONL log; a JSON summary is written at the
end and the process exit code is 0 only if every step passed.

Usage (from the repo root, PX4 SITL already running):
    python control/phase1_flight.py                 # uses configs/flight.yaml
    python control/phase1_flight.py --hover 20      # override hover duration
"""
from __future__ import annotations

import argparse
import asyncio
import json
import os
import sys
import time
from datetime import datetime
from pathlib import Path
from typing import Any

from mavsdk import System

DEFAULTS: dict[str, Any] = {
    "connection": "udpin://0.0.0.0:14540",
    "takeoff_altitude_m": 2.5,
    "hover_duration_s": 10,
    "altitude_tolerance_m": 0.5,
    "timeouts_s": {"connect": 30, "health": 60, "takeoff": 30, "landing": 60},
    "log_dir": "experiments/results/phase1",
}


def load_config(path: Path) -> dict[str, Any]:
    cfg = json.loads(json.dumps(DEFAULTS))
    if path.exists():
        try:
            import yaml  # installed with ultralytics; optional
            with open(path) as f:
                user = yaml.safe_load(f) or {}
            for k, v in user.items():
                if isinstance(v, dict) and isinstance(cfg.get(k), dict):
                    cfg[k].update(v)
                else:
                    cfg[k] = v
        except ImportError:
            print(f"[warn] PyYAML not installed, using defaults instead of {path}")
    return cfg


class FlightLog:
    """Structured JSONL log + step results for the summary."""

    def __init__(self, log_dir: Path) -> None:
        log_dir.mkdir(parents=True, exist_ok=True)
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        self.path = log_dir / f"phase1_flight_{stamp}.jsonl"
        self.summary_path = log_dir / f"phase1_summary_{stamp}.json"
        self.f = open(self.path, "w")
        self.t0 = time.time()
        self.steps: list[dict[str, Any]] = []

    def event(self, kind: str, **data: Any) -> None:
        rec = {"t": round(time.time() - self.t0, 3), "event": kind, **data}
        self.f.write(json.dumps(rec) + "\n")
        self.f.flush()

    def step(self, name: str, ok: bool, detail: str = "", **data: Any) -> None:
        rec = {"step": name, "ok": ok, "detail": detail,
               "t": round(time.time() - self.t0, 3), **data}
        self.steps.append(rec)
        self.event("step", **rec)
        print(f"[{'PASS' if ok else 'FAIL'}] {name:22s} {detail}")

    def close(self, cfg: dict[str, Any]) -> bool:
        passed = bool(self.steps) and all(s["ok"] for s in self.steps)
        summary = {"result": "PASS" if passed else "FAIL",
                   "duration_s": round(time.time() - self.t0, 2),
                   "config": cfg, "steps": self.steps,
                   "log": str(self.path)}
        with open(self.summary_path, "w") as f:
            json.dump(summary, f, indent=2)
        self.f.close()
        print(f"\nRESULT: {summary['result']}  |  log: {self.path}  |  summary: {self.summary_path}")
        return passed


async def first(gen, predicate, timeout: float):
    """Return the first item of an async telemetry stream that matches predicate."""
    async def _wait():
        async for item in gen:
            if predicate(item):
                return item
    return await asyncio.wait_for(_wait(), timeout=timeout)


async def run(cfg: dict[str, Any], log: FlightLog) -> None:
    to = cfg["timeouts_s"]
    alt_target = float(cfg["takeoff_altitude_m"])
    tol = float(cfg["altitude_tolerance_m"])
    drone = System()

    # 1-2) connect
    await drone.connect(system_address=cfg["connection"])
    try:
        await first(drone.core.connection_state(), lambda s: s.is_connected, to["connect"])
        log.step("connect", True, cfg["connection"])
    except asyncio.TimeoutError:
        log.step("connect", False, f"no PX4 heartbeat within {to['connect']} s")
        return

    # 3) health + position estimate
    try:
        await first(drone.telemetry.health(),
                    lambda h: h.is_global_position_ok and h.is_home_position_ok
                    and h.is_local_position_ok, to["health"])
        log.step("health_check", True, "global, local and home position OK")
    except asyncio.TimeoutError:
        log.step("health_check", False, f"position estimate not ready within {to['health']} s")
        return

    # latest altitude, kept up to date in the background
    state = {"alt": 0.0}

    async def track_alt():
        async for p in drone.telemetry.position():
            state["alt"] = p.relative_altitude_m
            log.event("telemetry", rel_alt_m=round(p.relative_altitude_m, 3))

    alt_task = asyncio.ensure_future(track_alt())

    try:
        # 4) arm
        try:
            await drone.action.arm()
            await first(drone.telemetry.armed(), lambda a: a, 10)
            log.step("arm", True)
        except Exception as e:  # ActionError or timeout
            log.step("arm", False, repr(e))
            return

        # 5) takeoff
        await drone.action.set_takeoff_altitude(alt_target)
        await drone.action.takeoff()
        t_start = time.time()
        while abs(state["alt"] - alt_target) > tol:
            if time.time() - t_start > to["takeoff"]:
                log.step("takeoff", False, f"altitude {state['alt']:.2f} m after {to['takeoff']} s")
                await drone.action.land()
                return
            await asyncio.sleep(0.1)
        log.step("takeoff", True, f"reached {state['alt']:.2f} m in {time.time() - t_start:.1f} s")

        # 6-7) hover: altitude must stay inside the tolerance band
        hover = float(cfg["hover_duration_s"])
        lo, hi, t_h = 1e9, -1e9, time.time()
        while time.time() - t_h < hover:
            lo, hi = min(lo, state["alt"]), max(hi, state["alt"])
            await asyncio.sleep(0.1)
        ok = (alt_target - tol) <= lo and hi <= (alt_target + tol)
        log.step("hover", ok, f"{hover:.0f} s, altitude range {lo:.2f}-{hi:.2f} m "
                 f"(target {alt_target}±{tol})", min_alt=lo, max_alt=hi)

        # 8) land
        await drone.action.land()
        t_l = time.time()
        try:
            await first(drone.telemetry.in_air(), lambda a: not a, to["landing"])
            log.step("landing", True, f"touchdown after {time.time() - t_l:.1f} s")
        except asyncio.TimeoutError:
            log.step("landing", False, f"still in air after {to['landing']} s")
            return

        # 9) disarm confirmation (PX4 auto-disarms after landing)
        try:
            await first(drone.telemetry.armed(), lambda a: not a, 20)
            log.step("disarm", True, "vehicle disarmed")
        except asyncio.TimeoutError:
            log.step("disarm", False, "still armed 20 s after touchdown")
    finally:
        alt_task.cancel()


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--config", default="configs/flight.yaml")
    ap.add_argument("--hover", type=float, help="override hover duration (s)")
    ap.add_argument("--alt", type=float, help="override takeoff altitude (m)")
    args = ap.parse_args()

    cfg = load_config(Path(args.config))
    if args.hover is not None:
        cfg["hover_duration_s"] = args.hover
    if args.alt is not None:
        cfg["takeoff_altitude_m"] = args.alt

    log = FlightLog(Path(cfg["log_dir"]))
    log.event("start", config=cfg, python=sys.version.split()[0], cwd=os.getcwd())
    try:
        asyncio.run(run(cfg, log))
    except KeyboardInterrupt:
        log.step("aborted", False, "interrupted by operator")
    except Exception as e:  # unexpected error is a failed run, never a pass
        log.step("exception", False, repr(e))
    return 0 if log.close(cfg) else 1


if __name__ == "__main__":
    sys.exit(main())
