"""Minimal FAKE of the mavsdk API used by control/phase1_flight.py.
For offline logic tests only - NOT a simulation and never evidence of a flight.
Behaviour is switched with FAKE_SCENARIO: nominal | arm_denied | never_lands | no_heartbeat"""
import asyncio, os

SCEN = os.environ.get("FAKE_SCENARIO", "nominal")


class _Obj:
    def __init__(self, **kw): self.__dict__.update(kw)


class System:
    def __init__(self):
        st = self.st = {"alt": 0.0, "armed": False, "in_air": False, "target": 2.5, "phase": "ground"}
        self.core, self.telemetry, self.action = _Obj(), _Obj(), _Obj()

        async def conn():
            while SCEN == "no_heartbeat":
                await asyncio.sleep(1)
            yield _Obj(is_connected=True)
        self.core.connection_state = conn

        async def health():
            yield _Obj(is_global_position_ok=True, is_home_position_ok=True, is_local_position_ok=True)
        self.telemetry.health = health

        async def stream(fn):
            while True:
                yield fn()
                await asyncio.sleep(0.02)
        self.telemetry.position = lambda: stream(lambda: _Obj(relative_altitude_m=st["alt"]))
        self.telemetry.armed = lambda: stream(lambda: st["armed"])
        self.telemetry.in_air = lambda: stream(lambda: st["in_air"])

        async def arm():
            if SCEN == "arm_denied":
                raise RuntimeError("COMMAND_DENIED")
            st["armed"] = True
        async def set_alt(a): st["target"] = a
        async def takeoff(): st["phase"] = "up"; st["in_air"] = True
        async def land(): st["phase"] = "down"
        self.action.arm, self.action.set_takeoff_altitude = arm, set_alt
        self.action.takeoff, self.action.land = takeoff, land

    async def connect(self, system_address=None):
        async def physics():
            st = self.st
            while True:
                if st["phase"] == "up":
                    st["alt"] = min(st["target"], st["alt"] + 0.1)
                elif st["phase"] == "down" and SCEN != "never_lands":
                    st["alt"] = max(0.0, st["alt"] - 0.15)
                    if st["alt"] == 0.0:
                        st["in_air"] = False; st["armed"] = False
                await asyncio.sleep(0.02)
        asyncio.ensure_future(physics())
