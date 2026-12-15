"""Emergency landing pipeline state machine (Phase 5). Simulation only.

States (master plan §7.7):
  IDLE -> NORMAL_FLIGHT -> EMERGENCY_DETECTED -> IMAGE_ACQUISITION -> HAZARD_DETECTION
  -> LANDING_SITE_PLANNING -> TARGET_VALIDATION -> NAVIGATION_TO_TARGET -> LANDING -> LANDED
Failure states: PERCEPTION_FAILURE, PLANNING_FAILURE, NAVIGATION_FAILURE,
  COMMUNICATION_FAILURE, LANDING_FAILURE.
Every failure state commands PX4 Hold (loiter in place) and records the reason; the
system never invents a target and never descends without a verified target.

Entry/exit/timeout per state are listed in STATE_TABLE and in docs/emergency_pipeline.md.
"""
from __future__ import annotations

import asyncio
import json
import math
import time
from enum import Enum
from pathlib import Path
from typing import Optional

import cv2
from mavsdk.offboard import PositionNedYaw

from control.emergency_manager import EmergencyManager
from control.mavsdk_client import FlightError, MavsdkClient
from perception.camera.gz_camera import GzCamera
from perception.detection.hazard_detector import HazardDetector, draw_detections
from planning.ground_projection import Intrinsics, world_enu_to_ned
from planning.landing_selector import draw_plan, plan, public


class S(str, Enum):
    IDLE = "IDLE"
    NORMAL_FLIGHT = "NORMAL_FLIGHT"
    EMERGENCY_DETECTED = "EMERGENCY_DETECTED"
    IMAGE_ACQUISITION = "IMAGE_ACQUISITION"
    HAZARD_DETECTION = "HAZARD_DETECTION"
    LANDING_SITE_PLANNING = "LANDING_SITE_PLANNING"
    TARGET_VALIDATION = "TARGET_VALIDATION"
    NAVIGATION_TO_TARGET = "NAVIGATION_TO_TARGET"
    LANDING = "LANDING"
    LANDED = "LANDED"
    PERCEPTION_FAILURE = "PERCEPTION_FAILURE"
    PLANNING_FAILURE = "PLANNING_FAILURE"
    NAVIGATION_FAILURE = "NAVIGATION_FAILURE"
    COMMUNICATION_FAILURE = "COMMUNICATION_FAILURE"
    LANDING_FAILURE = "LANDING_FAILURE"


FAILURES = {S.PERCEPTION_FAILURE, S.PLANNING_FAILURE, S.NAVIGATION_FAILURE,
            S.COMMUNICATION_FAILURE, S.LANDING_FAILURE}

# state: (entry condition, exit condition, timeout behaviour)
STATE_TABLE = {
    S.IDLE: ("start", "connected, healthy, airborne at cruise altitude",
             "connect/health/takeoff timeout -> COMMUNICATION_FAILURE"),
    S.NORMAL_FLIGHT: ("airborne", "emergency trigger", "no trigger in time -> end (no emergency)"),
    S.EMERGENCY_DETECTED: ("trigger", "vehicle stopped and tilt < max_tilt", "3 s -> continue"),
    S.IMAGE_ACQUISITION: ("vehicle stopped", "fresh (<0.5 s), good-quality frame",
                          "3 s -> PERCEPTION_FAILURE"),
    S.HAZARD_DETECTION: ("frame", "detector ok", "error or > 2 s -> PERCEPTION_FAILURE"),
    S.LANDING_SITE_PLANNING: ("detections", "valid target", "no site / > 1 s -> PLANNING_FAILURE"),
    S.TARGET_VALIDATION: ("target", "target finite and within range",
                          "invalid -> PLANNING_FAILURE"),
    S.NAVIGATION_TO_TARGET: ("validated target", "above target at verify altitude",
                             "60 s -> NAVIGATION_FAILURE, telemetry loss -> COMMUNICATION_FAILURE"),
    S.LANDING: ("target re-verified from above", "touchdown + disarm", "90 s -> LANDING_FAILURE"),
}


class EmergencyLandingPipeline:
    def __init__(self, client: MavsdkClient, cam: GzCamera, detector: HazardDetector,
                 planner_cfg: dict, ecfg: dict, out_dir: Path, run_id: str,
                 inject: str = "none", world: str = "", gz_spawn=None):
        self.c, self.cam, self.det = client, cam, detector
        self.pcfg, self.ecfg, self.mcfg = planner_cfg, ecfg, ecfg["mission"]
        self.to = ecfg["timeouts_s"]
        self.out, self.run_id, self.inject, self.world = out_dir, run_id, inject, world
        self.gz_spawn = gz_spawn          # callable(north, east) used by the S14 injection
        self.state = S.IDLE
        self.t0 = time.time()
        self.events: list[dict] = []
        self.metrics: dict = {}
        self.log_f = open(out_dir / f"{run_id}_events.jsonl", "w")
        self.target: Optional[dict] = None
        self.replans = 0
        self.em = EmergencyManager(ecfg)

    # ---- logging ---------------------------------------------------------------------
    def log(self, event: str, **data) -> None:
        s = self.c.state
        e = {"t": round(time.time() - self.t0, 3), "state": self.state.value, "event": event,
             "pos_ned": [round(s.north, 2), round(s.east, 2), round(s.down, 2)],
             "yaw": round(s.yaw_deg, 1), **data}
        self.events.append(e)
        self.log_f.write(json.dumps(e, default=str) + "\n")
        self.log_f.flush()
        print(f"[{e['t']:7.2f}] {self.state.value:22s} {event} "
              f"{json.dumps(data, default=str)[:160]}", flush=True)

    def go(self, new: S, **data) -> None:
        self.log("exit", to=new.value)
        self.state = new
        self.log("enter", **data)

    async def fail(self, state: S, reason: str, **data) -> dict:
        self.go(state, reason=reason, **data)
        try:
            await self.c.hold()
            self.log("safe_hold", seconds=self.ecfg["safe_hold_s"])
            await asyncio.sleep(self.ecfg["safe_hold_s"])
        except Exception as exc:  # noqa: BLE001 - hold is best effort in a failure state
            self.log("hold_command_failed", error=str(exc))
        return self.result(False, reason)

    def result(self, ok: bool, reason: str) -> dict:
        self.metrics["total_s"] = round(time.time() - self.t0, 2)
        r = {"run_id": self.run_id, "world": self.world, "inject": self.inject, "ok": ok,
             "final_state": self.state.value, "reason": reason, "metrics": self.metrics,
             "target": self.target, "replans": self.replans,
             "states": [e["state"] for e in self.events if e["event"] == "enter"]}
        self.log("result", ok=ok, reason=reason)
        self.log_f.close()
        return r

    def telemetry_ok(self) -> bool:
        return self.c.telemetry_age() <= self.to["telemetry_max_age"]

    # ---- perception + planning for the current view ----------------------------------
    async def acquire(self, after_wall: float):
        """Fresh good frame taken after `after_wall`, or (None, reason)."""
        t_end = time.time() + self.to["image_acquisition"]
        reason = "camera_unavailable"
        while time.time() < t_end:
            f = self.cam.latest(max_age_s=self.to["frame_max_age"])
            if f is not None and f.wall_time > after_wall:
                if f.quality.get("ok"):
                    return f, ""
                reason = f"low_quality:{','.join(f.quality.get('reasons', []))}"
            elif self.cam.latest() is not None:
                reason = "stale_image"
            await asyncio.sleep(0.02)
        return None, reason

    def intrinsics(self) -> Optional[Intrinsics]:
        k = self.cam.intrinsics
        return None if k is None else Intrinsics(k.fx, k.fy, k.cx, k.cy, k.width, k.height)

    def detect(self, frame) -> dict:
        if self.inject == "yolo_failure":
            return {"ok": False, "error": "injected YOLO inference failure", "detections": [],
                    "inference_ms": 0.0}
        return self.det.detect(frame.image, frame.sim_time)

    async def perceive_and_plan(self, tag: str):
        """IMAGE_ACQUISITION -> HAZARD_DETECTION -> LANDING_SITE_PLANNING. Returns
        (plan_result, None) or (None, failure_coroutine)."""
        self.go(S.IMAGE_ACQUISITION, tag=tag)
        t_req = time.time()
        if self.inject == "camera_failure":
            self.cam.stop()
            self.log("injected", what="camera subscription stopped")
        await asyncio.sleep(0.15)
        frame, why = await self.acquire(t_req)
        if frame is None:
            return None, self.fail(S.PERCEPTION_FAILURE, why)
        snap = (self.c.state.north, self.c.state.east, self.c.state.rel_alt,
                self.c.state.yaw_deg, self.c.state.tilt_deg)
        self.log("frame", seq=frame.seq, sim_time=frame.sim_time, age_s=round(time.time() - frame.wall_time, 3),
                 quality=frame.quality, alt=round(snap[2], 2), tilt=round(snap[4], 2))
        self.metrics.setdefault("t_first_frame_s", round(time.time() - self.t0, 2))

        self.go(S.HAZARD_DETECTION)
        t_d = time.time()
        det = self.detect(frame)
        dt = time.time() - t_d
        self.log("detections", ok=det.get("ok"), n=len(det.get("detections", [])),
                 inference_ms=det.get("inference_ms"), error=det.get("error"),
                 classes=[d["class_name"] for d in det.get("detections", [])])
        if not det.get("ok"):
            return None, self.fail(S.PERCEPTION_FAILURE, "yolo_inference_failed", error=det.get("error"))
        if dt > self.to["hazard_detection"]:
            return None, self.fail(S.PERCEPTION_FAILURE, "detection_timeout", seconds=round(dt, 2))
        cv2.imwrite(str(self.out / f"{self.run_id}_{tag}_det.jpg"), draw_detections(frame.image, det))

        self.go(S.LANDING_SITE_PLANNING)
        k = self.intrinsics()
        budget = 0.0 if self.inject == "planner_timeout" else self.to["planning"]
        res = plan(det, frame.quality, snap[2], k, self.pcfg, yaw_deg=snap[3], veh_north=snap[0],
                   veh_east=snap[1], tilt_deg=snap[4], time_budget_s=budget)
        if k is not None:
            cv2.imwrite(str(self.out / f"{self.run_id}_{tag}_plan.jpg"), draw_plan(frame.image, res, k, snap[2]))
        pub = public(res)
        self.log("plan", **{x: pub.get(x) for x in ("ok", "reason", "selected", "counts", "time_ms")})
        if not res["ok"]:
            return None, self.fail(S.PLANNING_FAILURE, res["reason"], counts=pub.get("counts"))
        return res, None

    # ---- main --------------------------------------------------------------------------
    async def run(self) -> dict:
        m = self.mcfg
        self.log("enter")
        try:
            await self.c.connect(30)
            await self.c.wait_health(60)
            await self.c.arm_and_takeoff(m["cruise_altitude_m"], timeout=40)
            yaw = self.c.state.yaw_deg
            await self.c.start_offboard_here()
        except FlightError as exc:
            return await self.fail(S.COMMUNICATION_FAILURE, f"startup: {exc}")

        # NORMAL_FLIGHT: fly towards the survey point until the emergency triggers
        self.go(S.NORMAL_FLIGHT, trigger=self.em.mode)
        sn, se = world_enu_to_ned(*m["survey_point_enu"])
        alt = m["cruise_altitude_m"]
        await self.c.drone.offboard.set_position_ned(
            PositionNedYaw(sn, se, -alt, yaw))
        self.em.start()
        t_nf = time.time()
        while not self.em.check():
            if not self.telemetry_ok():
                return await self.fail(S.COMMUNICATION_FAILURE, "telemetry_lost_in_normal_flight")
            if time.time() - t_nf > self.ecfg["timeouts_s"]["normal_flight"]:
                self.log("no_emergency")
                return self.result(True, "no_emergency_triggered")
            await asyncio.sleep(0.1)
        t_em = time.time()
        self.metrics["emergency_detection_delay_s"] = round(t_em - self.em.triggered_at, 3)

        self.go(S.EMERGENCY_DETECTED, reason=self.em.reason, sim_battery=round(self.em.battery_pct(), 1))
        s = self.c.state
        await self.c.drone.offboard.set_position_ned(
            PositionNedYaw(s.north, s.east, -alt, yaw))
        t_stop = time.time()
        while time.time() - t_stop < 6.0:
            if self.c.state.tilt_deg < 2.0 and time.time() - t_stop > 2.0:
                break
            await asyncio.sleep(0.1)
        self.log("stopped", tilt=round(self.c.state.tilt_deg, 2), settle_s=round(time.time() - t_stop, 2))

        tag = "initial"
        while True:
            res, failure = await self.perceive_and_plan(tag)
            if failure is not None:
                return await failure
            sel = res["selected"]
            self.metrics.setdefault("emergency_to_selection_s", round(time.time() - t_em, 2))
            self.metrics.setdefault("planning_ms", res["time_ms"])

            self.go(S.TARGET_VALIDATION)
            d = math.hypot(sel["north_m"] - self.c.state.north, sel["east_m"] - self.c.state.east)
            if not all(math.isfinite(v) for v in (sel["north_m"], sel["east_m"])) \
                    or d > m["max_target_distance_m"] or not sel["valid"]:
                return await self.fail(S.PLANNING_FAILURE, "target_invalid", distance=round(d, 2))
            self.target = {"north_m": sel["north_m"], "east_m": sel["east_m"], "score": sel["score"],
                           "clearance_m": sel["clearance_m"], "distance_m": round(d, 2)}
            self.log("target_valid", **self.target)
            if self.inject == "target_becomes_invalid" and tag == "initial" and self.gz_spawn:
                ok = self.gz_spawn(sel["north_m"], sel["east_m"])
                self.log("injected", what="person spawned at the selected target", ok=ok)

            # NAVIGATION_TO_TARGET at cruise altitude, then down to the verify altitude
            self.go(S.NAVIGATION_TO_TARGET)
            if self.inject == "telemetry_loss":
                self.c.inject_telemetry_freeze = True
                self.log("injected", what="telemetry updates frozen")
            t_nav = time.time()
            try:
                await self.c.goto_ned(sel["north_m"], sel["east_m"], -alt, yaw, tol_xy=0.4,
                                      tol_z=0.5, timeout=self.to["navigation"],
                                      max_telemetry_age=self.to["telemetry_max_age"])
                await self.c.goto_ned(sel["north_m"], sel["east_m"], -m["verify_altitude_m"], yaw,
                                      tol_xy=0.4, tol_z=0.4, timeout=self.to["navigation"],
                                      max_telemetry_age=self.to["telemetry_max_age"])
            except FlightError as exc:
                st = S.COMMUNICATION_FAILURE if "telemetry" in str(exc) else S.NAVIGATION_FAILURE
                return await self.fail(st, str(exc))
            self.metrics["navigation_s"] = round(self.metrics.get("navigation_s", 0) + time.time() - t_nav, 2)
            await asyncio.sleep(2.0)   # settle before the check

            # VERIFY target from above: the point below the vehicle must still be valid
            res2, failure = await self.perceive_and_plan(f"verify{self.replans}")
            if failure is not None:
                return await failure
            below = [c for c in res2["candidates"]
                     if math.hypot(c.fwd, c.right) <= m["final_check_radius_m"] and c.valid]
            self.log("verify", valid_below=len(below), hazards=res2["counts"]["hazards"])
            if below:
                break
            self.replans += 1
            if self.replans > self.ecfg["max_replans"]:
                return await self.fail(S.PLANNING_FAILURE, "target_invalid_after_replans")
            self.log("target_no_longer_valid", replan=self.replans)
            tag = f"replan{self.replans}"
            alt = m["verify_altitude_m"]

        # LANDING: controlled descent with PX4 land, touchdown and disarm confirmed
        self.go(S.LANDING)
        try:
            await self.c.drone.offboard.stop()
        except Exception:  # noqa: BLE001
            pass
        t_land = time.time()
        try:
            await self.c.land_and_disarm(self.to["landing"])
        except FlightError as exc:
            return await self.fail(S.LANDING_FAILURE, str(exc))
        await asyncio.sleep(1.0)
        s = self.c.state
        err = math.hypot(s.north - self.target["north_m"], s.east - self.target["east_m"])
        self.metrics.update(landing_s=round(time.time() - t_land, 2),
                            landing_error_m=round(err, 2),
                            touchdown_ned=[round(s.north, 2), round(s.east, 2)],
                            emergency_to_landed_s=round(time.time() - t_em, 2),
                            touchdown_rel_alt_m=round(s.rel_alt, 2))
        # Landing confirmation: PX4 also reports "landed" on top of a tree or a roof.
        # Touchdown well above the take-off ground level, or far from the target
        # (pushed during descent), is NOT accepted as a successful landing.
        if s.rel_alt > self.mcfg.get("max_touchdown_rel_alt_m", 1.0):
            return await self.fail(S.LANDING_FAILURE, "touchdown_above_ground_level",
                                   rel_alt=round(s.rel_alt, 2))
        if err > self.mcfg.get("max_touchdown_error_m", 2.0):
            return await self.fail(S.LANDING_FAILURE, "touchdown_far_from_target",
                                   error_m=round(err, 2))
        self.go(S.LANDED, landing_error_m=round(err, 2))
        return self.result(True, "landed")
