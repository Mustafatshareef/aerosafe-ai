import asyncio, json, math, os, socket, time
from datetime import datetime
from mavsdk import System
from mavsdk.offboard import OffboardError, VelocityBodyYawspeed, PositionNedYaw, VelocityNedYaw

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
MISSION_TIME = 600.0    # s  then LAND (v3 patrols until the operator acts)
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
F_RATE = 0.4            # m/s  final descent rate below F_FAST_ABOVE (never stops, never climbs)
F_FAST_RATE = 1.2       # m/s  fast fall while high: the forward camera only sees landing ground below ~5 m
F_FAST_ABOVE = 5.0      # m
F_VH = 4.0              # m/s  horizontal speed PX4 can reach while falling (reach estimate)
F_SWEEP = 60.0          # deg/s  turn to look around while no site is chosen
F_SEARCH_RATE = 0.15    # m/s  slower (still descending) while no site is chosen -> more time to find one
F_BLOCK_HOLD = 0.6      # s  an object must stay on the target this long before we re-target (no ping-pong)
F_COMMIT_ALT = 1.2      # m  below this, with the target close, we are committed: no more re-targeting
PERSON_MEMORY = 8.0     # s  remember where people were seen (they walk, and leave the camera view)
SITE_CLEAR = 3.5        # m  a new site must be this far from every remembered person
ESCAPE_DIST = 3.0       # m  last resort: slide this far away from the nearest person before touchdown
LANDING_RADIUS = 3.0    # m  an object this close to the target aborts the landing
ARRIVE_TOL = 0.5        # m  horizontal error to start the descent
DESCENT_RATE = 0.5      # m/s
CRUISE_ALT = 4.0        # m  altitude used to search/abort (forward camera sees ground from ~2.6 x alt)

# ---- v3: patrol over the pitch at 10 m ----
# The camera is fixed and looks straight ahead. From 10 m the people are below its view,
# so the filming orbit flies at 4.5 m (above heads, people still in the picture).
PATROL_ALT = 4.5        # m
PATROL_SPEED = 1.5      # m/s along the orbit
ORBIT_CENTER = (0.0, 18.0)   # (N, E) metres from take-off = middle of the people on the pitch
ORBIT_RADIUS = 9.0     # m  (clear of the trees and benches)
STATUS_ADDR = ("127.0.0.1", 15002)   # supervisor -> perception window (HUD)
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

    ssock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)   # HUD status to perception
    esock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    esock.bind(EMERG_ADDR)
    esock.setblocking(False)

    print("Arming and taking off...")
    await drone.action.set_takeoff_altitude(PATROL_ALT)
    await drone.action.arm()
    await drone.action.takeoff()
    t_up = time.time()
    while -tel["d"] < PATROL_ALT - 0.7 and time.time() - t_up < 30:
        await asyncio.sleep(0.2)
    print(f"Reached {-tel['d']:.1f} m. Starting filming orbit around the pitch.")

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
    orbit_th = math.atan2(tel["e"] - ORBIT_CENTER[1], tel["n"] - ORBIT_CENTER[0])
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
        mode, hold, cands, sel_start = "EMERGENCY_SELECT", (tel["n"], tel["e"], max(tel["d"], -CRUISE_ALT)), [], now
        scan.update(yaw=tel["yaw"], steps=0, settled=None)
        print(f"[{now:.1f}] -> EMERGENCY_SELECT ({reason}): hovering, AI searching for a landing site...")

    forced = {"yaw": 0.0, "hold": (0.0, 0.0), "down": 0.0, "blocked_since": None, "escape": None}
    seen = []   # (n, e, t) of obstacles seen recently, in world NED

    def remember(now):
        """Store the world position of every fresh obstacle; forget old ones."""
        if last and now - last.get("t", 0.0) < MAX_AGE:
            for f, r in last.get("obstacles", []):
                on, oe = body_to_ned(f, r)
                seen.append((on, oe, now))
        seen[:] = [o for o in seen if now - o[2] < PERSON_MEMORY]

    def near_person(n, e, radius):
        return any(math.hypot(o[0] - n, o[1] - e) < radius for o in seen)

    def start_forced(now):
        nonlocal mode, target
        mode, target = "FORCED", None
        forced.update(yaw=tel["yaw"], hold=(tel["n"], tel["e"]), down=tel["d"], blocked_since=None, escape=None)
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
            remember(now)              # world positions of people seen recently (all modes)
            yaw = tel["yaw"]
            state = sup.state

            if mode == "NORMAL":
                # PATROL = filming orbit around the people, camera always pointing at the middle
                # of the pitch. Perception lost -> hold the orbit point (no flying blind).
                state = "PATROL"
                if now - t0 > MISSION_TIME:
                    print("Mission time over -> LAND")
                    break
                stale = (not last) or now - last.get("t", 0.0) > MAX_AGE
                if stale:
                    state = "PATROL_HOLD"
                else:
                    orbit_th += (PATROL_SPEED / ORBIT_RADIUS) / RATE
                pn = ORBIT_CENTER[0] + ORBIT_RADIUS * math.cos(orbit_th)
                pe = ORBIT_CENTER[1] + ORBIT_RADIUS * math.sin(orbit_th)
                look = math.degrees(math.atan2(ORBIT_CENTER[1] - tel["e"], ORBIT_CENTER[0] - tel["n"]))
                await drone.offboard.set_position_ned(PositionNedYaw(pn, pe, -PATROL_ALT, look))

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
                if alt > F_FAST_ABOVE:
                    rate = F_FAST_RATE
                elif target is None:
                    rate = F_SEARCH_RATE
                else:
                    rate = F_RATE
                forced["down"] = max(min(forced["down"] + rate / RATE, 0.0), tel["d"])   # never climbs
                reach = 0.8 * F_VH * alt / F_RATE                            # where we can still get to
                fresh = last and now - last.get("t", 0.0) < MAX_AGE
                if target is not None:
                    tdist = math.hypot(target[0] - tel["n"], target[1] - tel["e"])
                    committed = alt < F_COMMIT_ALT and tdist < 2.0
                    recent = any(now - o[2] < 1.5 and math.hypot(o[0] - target[0], o[1] - target[1]) < LANDING_RADIUS
                                 for o in seen)
                    if (site_blocked(now) or recent) and not committed:
                        if forced["blocked_since"] is None:
                            forced["blocked_since"] = now
                        elif now - forced["blocked_since"] > F_BLOCK_HOLD:
                            print(f"[{now:.1f}] target blocked by a person -> re-targeting while descending")
                            target, forced["blocked_since"] = None, None
                            forced["hold"] = (tel["n"], tel["e"])
                    else:
                        forced["blocked_since"] = None
                site = last.get("landing", {}) if fresh else {}
                if target is None and site.get("ok"):
                    tn, te = body_to_ned(site["fwd"], site["right"])
                    d = math.hypot(tn - tel["n"], te - tel["e"])
                    if d <= reach and not near_person(tn, te, SITE_CLEAR):
                        target, forced["escape"] = (tn, te), None
                        print(f"[{now:.1f}] FORCED: steering to site N={tn:.1f} E={te:.1f} "
                              f"({d:.1f} m away, reach {reach:.1f} m, alt {alt:.1f} m)")
                if target is None:
                    sp_n, sp_e = forced["hold"]
                    if alt < 2.0 and seen:
                        # last resort: no site left -> at least move away from the nearest person
                        if forced["escape"] is None:
                            o = min(seen, key=lambda o: math.hypot(o[0] - tel["n"], o[1] - tel["e"]))
                            dn, de = tel["n"] - o[0], tel["e"] - o[1]
                            k = math.hypot(dn, de) or 1.0
                            if k < SITE_CLEAR:
                                forced["escape"] = (tel["n"] + dn / k * ESCAPE_DIST,
                                                    tel["e"] + de / k * ESCAPE_DIST)
                                print(f"[{now:.1f}] FORCED: no site reachable -> moving {ESCAPE_DIST:.0f} m "
                                      f"away from the nearest person ({k:.1f} m)")
                        if forced["escape"] is not None:
                            sp_n, sp_e = forced["escape"]
                    else:
                        forced["yaw"] = (forced["yaw"] + F_SWEEP / RATE + 180.0) % 360.0 - 180.0
                else:
                    sp_n, sp_e = target
                    if math.hypot(sp_n - tel["n"], sp_e - tel["e"]) > 1.0:
                        forced["yaw"] = math.degrees(math.atan2(sp_e - tel["e"], sp_n - tel["n"]))
                await drone.offboard.set_position_ned(
                    PositionNedYaw(sp_n, sp_e, forced["down"], forced["yaw"]))
                if alt < 0.4:
                    near = min((math.hypot(o[0] - tel["n"], o[1] - tel["e"]) for o in seen), default=99.0)
                    if target is not None:
                        err = math.hypot(target[0] - tel["n"], target[1] - tel["e"])
                        print(f"[{now:.1f}] FORCED -> LANDED {err:.2f} m from the selected safe site "
                              f"(nearest person seen {near:.1f} m)")
                    else:
                        print(f"[{now:.1f}] FORCED -> LANDED in place: no safe site was reachable "
                              f"(nearest person seen {near:.1f} m)")
                    break

            elif mode == "ABORT":
                await drone.offboard.set_position_ned(PositionNedYaw(hold[0], hold[1], hold[2], yaw))
                if -tel["d"] > CRUISE_ALT - 0.3:
                    start_select(now, "re-selecting after abort")

            status = {"t": now, "alt": round(-tel["d"], 1), "mode": state if mode == "NORMAL" else mode}
            if target is not None:
                status["target_dist"] = round(math.hypot(target[0] - tel["n"], target[1] - tel["e"]), 1)
            try:
                ssock.sendto(json.dumps(status).encode(), STATUS_ADDR)
            except OSError:
                pass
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
