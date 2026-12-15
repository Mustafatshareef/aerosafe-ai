import asyncio, json, math, os, socket, time
from datetime import datetime
from mavsdk import System
from mavsdk.offboard import OffboardError, VelocityBodyYawspeed, PositionNedYaw

ADDR = ("127.0.0.1", 15000)

# ---- Constraints (from the transition matrix) ----
D_AVOID = 10.0          # m  CRUISE -> AVOID
D_CRIT = 5.0            # m  -> HOVER
D_CLEAR = 12.0          # m  hysteresis exit
CLEAR_TIME = 2.0        # s  must stay clear before resuming
MAX_AGE = 0.5           # s  perception older than this -> HOVER
MIN_CONF = 0.4          # depth confidence below this -> distance not trusted
UNKNOWN_CLOSE_H = 0.4   # object seen, no distance, box taller than 40% of image -> treat as close
NEAR_MEMORY = 5.0       # s  an object seen < D_CLEAR in the last 5 s that loses its distance is NOT clear
HOVER_TIMEOUT = 60.0    # s  hover too long -> LAND (longer in v2 to leave time for the emergency demo)
MISSION_TIME = 120.0    # s  then LAND
V_CRUISE = 1.0          # m/s
V_AVOID = 0.4           # m/s
RATE = 20               # Hz

# ---- Emergency landing (v2) ----
EMERG_ADDR = ("127.0.0.1", 15001)   # scripts/emergency.sh sends "emergency" here
SELECT_TIME = 2.0       # s  hover while the AI picks a landing site
SCAN_STEP_DEG = 60.0    # deg  no safe site in view -> turn this much and look again
SCAN_MAX_STEPS = 5      #      6 directions = full 360 deg, then land in place
SCAN_SETTLE = 1.0       # s    wait after the turn before trusting the camera
YAW_TOL = 5.0           # deg

# ---- Forced landing (v2): the drone MUST keep descending, it may only steer ----
F_RATE = 0.2            # m/s  descent never stops (simulated loss of hover capability)
F_VH = 2.0              # m/s  assumed horizontal speed while falling (reach estimate)
F_SWEEP = 60.0          # deg/s  turn to look around while no site is chosen
LANDING_RADIUS = 3.0    # m  an object this close to the target aborts the landing
ARRIVE_TOL = 0.5        # m  horizontal error to start the descent
DESCENT_RATE = 0.5      # m/s
CRUISE_ALT = 2.5        # m
MAX_ABORTS = 2          # after this many aborts -> land in place


class Supervisor:
    def __init__(self):
        self.state = "CRUISE"
        self.reason = "start"
        self.clear_since = None
        self.hover_since = None
        self.last_near_t = -1e9   # last time a trusted obstacle was closer than D_CLEAR

    def _set(self, new, now, reason):
        if new != self.state:
            print(f"[{now:.1f}] {self.state} -> {new}  ({reason})")
            self.state = new
            self.reason = reason
            self.hover_since = now if new == "HOVER" else None
        return self.state

    def update(self, msg, now):
        # 1) perception health
        if msg is None:
            self.clear_since = None
            return self._set("HOVER", now, "no perception data")
        age = now - msg.get("t", 0.0)
        if age > MAX_AGE:
            self.clear_since = None
            return self._set("HOVER", now, f"perception stale {age:.2f}s")

        # 2) read and validate the measurement
        d = msg.get("nearest")
        conf = msg.get("conf", 0.0)
        if d is not None and conf < MIN_CONF:
            d = None                                   # untrusted distance
        unknown = msg.get("n_unknown", 0) > 0          # seen, but distance unknown
        unknown_h = msg.get("unknown_max_h", 0.0)
        if d is not None and d < D_CLEAR:
            self.last_near_t = now
        # unknown distance blocks "clear" only if the object was recently near (lost depth)
        # or looks big in the image. A small far object (beyond depth range) does not block.
        unknown_near = unknown and (now - self.last_near_t < NEAR_MEMORY or unknown_h > 0.2)

        # 3) danger
        if d is not None and d < D_CRIT:
            self.clear_since = None
            return self._set("HOVER", now, f"obstacle {d:.1f} m < {D_CRIT}")
        if unknown and unknown_h > UNKNOWN_CLOSE_H:
            self.clear_since = None
            return self._set("HOVER", now, "large object, distance unknown")
        if d is not None and d < D_AVOID:
            self.clear_since = None
            if self.state == "HOVER":
                return self.state                      # HOVER is latched until clear
            return self._set("AVOID", now, f"obstacle {d:.1f} m < {D_AVOID}")

        # 4) leaving AVOID / HOVER needs a confirmed clear path
        if self.state != "CRUISE":
            if unknown_near:
                self.clear_since = None                # recently-near object lost its distance: NOT clear
                return self.state
            if d is not None and d < D_CLEAR:
                self.clear_since = None                # hysteresis band
                return self.state
            if self.clear_since is None:
                self.clear_since = now
            if now - self.clear_since < CLEAR_TIME:
                return self.state

        self.clear_since = None
        return self._set("CRUISE", now, "path clear")


def open_log():
    os.makedirs("logs", exist_ok=True)
    path = os.path.join("logs", datetime.now().strftime("run_%Y%m%d_%H%M%S.jsonl"))
    print("Logging to", path)
    return open(path, "w")


async def main():
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(ADDR)
    sock.setblocking(False)

    drone = System()
    print("Connecting to PX4...")
    await drone.connect(system_address="udpin://0.0.0.0:14540")
    print("Waiting for drone...")
    async for s in drone.core.connection_state():
        if s.is_connected:
            break
    print("Connected. Waiting for GPS / home position...")
    async for h in drone.telemetry.health():
        if h.is_global_position_ok and h.is_home_position_ok:
            break

    # pre-flight check: never take off without live perception
    print("Waiting for live perception...")
    last = None
    while True:
        try:
            pkt, _ = sock.recvfrom(4096)
            msg = json.loads(pkt)
            if time.time() - msg.get("t", 0.0) < MAX_AGE:
                last = msg
                break
        except BlockingIOError:
            await asyncio.sleep(0.05)
        except (ValueError, UnicodeDecodeError):
            pass
    print("Perception OK.")

    tel = {"n": 0.0, "e": 0.0, "d": 0.0, "yaw": 0.0}

    async def pos_task():
        async for pv in drone.telemetry.position_velocity_ned():
            tel["n"], tel["e"], tel["d"] = pv.position.north_m, pv.position.east_m, pv.position.down_m

    async def att_task():
        async for a in drone.telemetry.attitude_euler():
            tel["yaw"] = a.yaw_deg

    asyncio.ensure_future(pos_task())
    asyncio.ensure_future(att_task())

    esock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    esock.bind(EMERG_ADDR)
    esock.setblocking(False)

    print("Arming and taking off...")
    await drone.action.set_takeoff_altitude(CRUISE_ALT)
    await drone.action.arm()
    await drone.action.takeoff()
    await asyncio.sleep(8)

    zero = VelocityBodyYawspeed(0.0, 0.0, 0.0, 0.0)
    await drone.offboard.set_velocity_body(zero)
    try:
        await drone.offboard.start()
    except OffboardError as e:
        print("Offboard start failed:", e)
        await drone.action.land()
        return
    print("Offboard started. State: CRUISE")

    # drop packets that piled up during takeoff (they are old), then wait for fresh ones
    while True:
        try:
            sock.recvfrom(4096)
        except BlockingIOError:
            break
    await asyncio.sleep(0.2)

    log = open_log()
    sup = Supervisor()
    t0 = time.time()
    tick = 0
    mode = "NORMAL"            # NORMAL | EMERGENCY_SELECT | EMERGENCY_GOTO | DESCENT | ABORT
    hold = None                # (n, e, d) held while selecting / aborting
    target = None              # (n, e) chosen landing site
    cands = []
    sel_start = 0.0
    down_cmd = 0.0
    aborts = 0

    def body_to_ned(fwd, right):
        psi = math.radians(tel["yaw"])
        return (tel["n"] + fwd * math.cos(psi) - right * math.sin(psi),
                tel["e"] + fwd * math.sin(psi) + right * math.cos(psi))

    def site_blocked(now):
        """True if a detected object is within LANDING_RADIUS of the target."""
        if not last or now - last.get("t", 0.0) > MAX_AGE or target is None:
            return False
        for f, r in last.get("obstacles", []):
            on, oe = body_to_ned(f, r)
            if math.hypot(on - target[0], oe - target[1]) < LANDING_RADIUS:
                return True
        return False

    scan = {"yaw": 0.0, "steps": 0, "settled": None}

    def start_select(now, reason):
        nonlocal mode, hold, cands, sel_start
        mode, hold, cands, sel_start = "EMERGENCY_SELECT", (tel["n"], tel["e"], tel["d"]), [], now
        scan.update(yaw=tel["yaw"], steps=0, settled=None)
        print(f"[{now:.1f}] -> EMERGENCY_SELECT ({reason}): hovering, AI searching for a landing site...")

    forced = {"yaw": 0.0, "hold": (0.0, 0.0), "down": 0.0}

    def start_forced(now):
        nonlocal mode, target
        mode, target = "FORCED", None
        forced.update(yaw=tel["yaw"], hold=(tel["n"], tel["e"]), down=tel["d"])
        print(f"[{now:.1f}] -> FORCED LANDING: cannot hover any more, descending at {F_RATE} m/s "
              f"and steering to a safe spot")

    def yaw_err(a, b):
        return (a - b + 180.0) % 360.0 - 180.0

    try:
        while True:
            while True:  # newest perception message
                try:
                    pkt, _ = sock.recvfrom(8192)
                except BlockingIOError:
                    break
                try:
                    last = json.loads(pkt)
                except (ValueError, UnicodeDecodeError):
                    print("Warning: bad perception packet ignored")
            while True:  # emergency trigger
                try:
                    pkt, _ = esock.recvfrom(256)
                except BlockingIOError:
                    break
                if b"forced" in pkt and mode == "NORMAL":
                    start_forced(time.time())
                elif b"emergency" in pkt and mode == "NORMAL":
                    start_select(time.time(), "EMERGENCY signal: simulated critical fault")

            now = time.time()
            yaw = tel["yaw"]
            state = sup.state

            if mode == "NORMAL":
                state = sup.update(last, now)
                if state == "HOVER" and sup.hover_since is not None \
                        and now - sup.hover_since > HOVER_TIMEOUT:
                    print("HOVER timeout -> LAND")
                    break
                if now - t0 > MISSION_TIME:
                    print("Mission time over -> LAND")
                    break
                v = {"CRUISE": V_CRUISE, "AVOID": V_AVOID}.get(state, 0.0)
                await drone.offboard.set_velocity_body(VelocityBodyYawspeed(v, 0.0, 0.0, 0.0))

            elif mode == "EMERGENCY_SELECT":
                await drone.offboard.set_position_ned(
                    PositionNedYaw(hold[0], hold[1], hold[2], scan["yaw"]))
                # only trust the camera once the drone has finished turning
                if abs(yaw_err(tel["yaw"], scan["yaw"])) < YAW_TOL:
                    if scan["settled"] is None:
                        scan["settled"] = now
                else:
                    scan["settled"] = None
                ready = scan["settled"] is not None and now - scan["settled"] >= SCAN_SETTLE
                site = last.get("landing", {}) if last else {}
                if ready and last and now - last.get("t", 0.0) < MAX_AGE and site.get("ok"):
                    cands.append(body_to_ned(site["fwd"], site["right"]))
                looked = ready and now - scan["settled"] >= SCAN_SETTLE + SELECT_TIME
                if looked and len(cands) >= 5:
                    recent = cands[-10:]
                    tn = sorted(c[0] for c in recent)[len(recent) // 2]
                    te = sorted(c[1] for c in recent)[len(recent) // 2]
                    target = (tn, te)
                    dist = math.hypot(tn - tel["n"], te - tel["e"])
                    print(f"[{now:.1f}] EMERGENCY_SELECT -> EMERGENCY_GOTO: site N={tn:.1f} E={te:.1f} "
                          f"({dist:.1f} m away, clearance >= {LANDING_RADIUS} m)")
                    print(f"      to test abort, put the person on the site: "
                          f"./scripts/move_person.sh {te:.1f} {tn:.1f}")
                    mode = "EMERGENCY_GOTO"
                elif looked and scan["steps"] < SCAN_MAX_STEPS:
                    scan["steps"] += 1
                    scan["yaw"] = (scan["yaw"] + SCAN_STEP_DEG + 180.0) % 360.0 - 180.0
                    scan["settled"], cands = None, []
                    print(f"[{now:.1f}] no safe site this way -> turning to look elsewhere "
                          f"(yaw {scan['yaw']:.0f} deg, {scan['steps']}/{SCAN_MAX_STEPS})")
                elif looked:
                    print(f"[{now:.1f}] no safe landing site in 360 deg -> LAND IN PLACE")
                    break

            elif mode == "EMERGENCY_GOTO":
                await drone.offboard.set_position_ned(
                    PositionNedYaw(target[0], target[1], -CRUISE_ALT, yaw))
                if site_blocked(now):
                    aborts += 1
                    print(f"[{now:.1f}] ABORT: object entered the landing circle ({aborts}/{MAX_ABORTS})")
                    if aborts >= MAX_ABORTS:
                        print("too many aborts -> LAND IN PLACE")
                        break
                    start_select(now, "landing site blocked")
                elif math.hypot(target[0] - tel["n"], target[1] - tel["e"]) < ARRIVE_TOL:
                    print(f"[{now:.1f}] EMERGENCY_GOTO -> DESCENT: over the landing site")
                    mode, down_cmd = "DESCENT", tel["d"]

            elif mode == "DESCENT":
                down_cmd = min(down_cmd + DESCENT_RATE / RATE, 0.0)
                await drone.offboard.set_position_ned(
                    PositionNedYaw(target[0], target[1], down_cmd, yaw))
                if site_blocked(now):
                    aborts += 1
                    print(f"[{now:.1f}] ABORT DESCENT: object entered the landing circle "
                          f"({aborts}/{MAX_ABORTS}) -> climbing")
                    if aborts >= MAX_ABORTS:
                        print("too many aborts -> LAND IN PLACE")
                        break
                    mode, hold = "ABORT", (tel["n"], tel["e"], -CRUISE_ALT)
                elif -tel["d"] < 0.4:
                    print(f"[{now:.1f}] DESCENT -> LANDED on the selected site")
                    break

            elif mode == "FORCED":
                alt = max(-tel["d"], 0.0)
                forced["down"] = min(forced["down"] + F_RATE / RATE, 0.0)   # never climbs
                reach = 0.8 * F_VH * alt / F_RATE                            # where we can still get to
                fresh = last and now - last.get("t", 0.0) < MAX_AGE
                if target is not None and site_blocked(now):
                    print(f"[{now:.1f}] target blocked by a person -> re-targeting while descending")
                    target = None
                site = last.get("landing", {}) if fresh else {}
                if target is None and site.get("ok"):
                    tn, te = body_to_ned(site["fwd"], site["right"])
                    d = math.hypot(tn - tel["n"], te - tel["e"])
                    if d <= reach:
                        target = (tn, te)
                        print(f"[{now:.1f}] FORCED: steering to site N={tn:.1f} E={te:.1f} "
                              f"({d:.1f} m away, reach {reach:.1f} m, alt {alt:.1f} m)")
                if target is None:
                    forced["yaw"] = (forced["yaw"] + F_SWEEP / RATE + 180.0) % 360.0 - 180.0
                    sp_n, sp_e = forced["hold"]
                else:
                    sp_n, sp_e = target
                    if math.hypot(sp_n - tel["n"], sp_e - tel["e"]) > 1.0:
                        forced["yaw"] = math.degrees(math.atan2(sp_e - tel["e"], sp_n - tel["n"]))
                await drone.offboard.set_position_ned(
                    PositionNedYaw(sp_n, sp_e, forced["down"], forced["yaw"]))
                if alt < 0.4:
                    if target is not None:
                        err = math.hypot(target[0] - tel["n"], target[1] - tel["e"])
                        print(f"[{now:.1f}] FORCED -> LANDED {err:.2f} m from the selected safe site")
                    else:
                        print(f"[{now:.1f}] FORCED -> LANDED in place: no safe site was reachable")
                    break

            elif mode == "ABORT":
                await drone.offboard.set_position_ned(PositionNedYaw(hold[0], hold[1], hold[2], yaw))
                if -tel["d"] > CRUISE_ALT - 0.3:
                    start_select(now, "re-selecting after abort")

            log.write(json.dumps({
                "t": round(now - t0, 3),
                "mode": mode,
                "state": state,
                "reason": sup.reason,
                "nearest": last.get("nearest") if last else None,
                "conf": last.get("conf") if last else None,
                "seq": last.get("seq") if last else None,
                "landing": last.get("landing") if last else None,
                "target": [round(target[0], 2), round(target[1], 2)] if target else None,
                "pos": [round(tel["n"], 2), round(tel["e"], 2), round(tel["d"], 2)],
                "age": round(now - last["t"], 3) if last else None,
            }) + "\n")
            tick += 1
            if tick % RATE == 0:
                log.flush()

            await asyncio.sleep(1.0 / RATE)
    finally:
        print("Landing...")
        log.close()
        try:
            await drone.offboard.stop()
        except OffboardError:
            pass
        await drone.action.land()


if __name__ == "__main__":
    asyncio.run(main())
