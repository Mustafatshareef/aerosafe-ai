import asyncio, json, os, socket, time
from datetime import datetime
from mavsdk import System
from mavsdk.offboard import OffboardError, VelocityBodyYawspeed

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
HOVER_TIMEOUT = 30.0    # s  hover too long -> LAND
MISSION_TIME = 60.0     # s  then LAND
V_CRUISE = 1.0          # m/s
V_AVOID = 0.4           # m/s
RATE = 20               # Hz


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

    print("Arming and taking off...")
    await drone.action.set_takeoff_altitude(2.5)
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
    try:
        while True:
            while True:  # read the newest perception message
                try:
                    pkt, _ = sock.recvfrom(4096)
                except BlockingIOError:
                    break
                try:
                    last = json.loads(pkt)
                except (ValueError, UnicodeDecodeError):
                    print("Warning: bad perception packet ignored")

            now = time.time()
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

            log.write(json.dumps({
                "t": round(now - t0, 3),
                "state": state,
                "reason": sup.reason,
                "nearest": last.get("nearest") if last else None,
                "conf": last.get("conf") if last else None,
                "n_dets": last.get("n_dets") if last else None,
                "n_unknown": last.get("n_unknown") if last else None,
                "age": round(now - last["t"], 3) if last else None,
                "vx_cmd": v,
            }) + "\n")
            tick += 1
            if tick % RATE == 0:
                log.flush()

            await asyncio.sleep(1.0 / RATE)
    finally:
        print("Landing...")
        log.close()
        await drone.offboard.set_velocity_body(zero)
        try:
            await drone.offboard.stop()
        except OffboardError:
            pass
        await drone.action.land()


if __name__ == "__main__":
    asyncio.run(main())
