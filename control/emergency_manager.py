"""Simulated emergency triggers (Phase 5). Simulation only.

The battery trigger is a simple linear model started when normal flight starts.
It is reproducible but it does NOT estimate the energy needed to reach a landing site.
"""
from __future__ import annotations

import os
import time
from typing import Callable, Optional


class EmergencyManager:
    def __init__(self, cfg: dict, clock: Callable[[], float] = time.time):
        self.cfg = cfg
        self.mode = cfg["trigger"]
        self._clock = clock
        self._t0: Optional[float] = None
        self.triggered_at: Optional[float] = None
        self.reason = ""

    def start(self) -> None:
        """Call when normal flight starts."""
        self._t0 = self._clock()
        if self.mode == "manual":
            try:
                os.remove(self.cfg["manual"]["flag_file"])
            except FileNotFoundError:
                pass

    def battery_pct(self) -> float:
        b = self.cfg["battery"]
        if self._t0 is None:
            return b["start_pct"]
        return max(0.0, b["start_pct"] - b["drain_pct_per_s"] * (self._clock() - self._t0))

    def check(self) -> bool:
        """True once the emergency condition holds (latched)."""
        if self.triggered_at is not None:
            return True
        if self._t0 is None:
            return False
        now = self._clock()
        if self.mode == "battery":
            pct = self.battery_pct()
            if pct < self.cfg["battery"]["critical_pct"]:
                self.reason = f"simulated battery {pct:.1f}% < {self.cfg['battery']['critical_pct']}%"
        elif self.mode == "timer":
            if now - self._t0 >= self.cfg["timer"]["after_s"]:
                self.reason = f"timer {self.cfg['timer']['after_s']} s"
        elif self.mode == "manual":
            if os.path.exists(self.cfg["manual"]["flag_file"]):
                self.reason = f"manual flag {self.cfg['manual']['flag_file']}"
        else:
            raise ValueError(f"unknown trigger {self.mode}")
        if self.reason:
            self.triggered_at = now
            return True
        return False
