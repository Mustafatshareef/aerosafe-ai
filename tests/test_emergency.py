"""Unit tests for the simulated emergency triggers (Phase 5). No simulator needed.
Run: .venv/bin/python -m pytest tests/test_emergency.py -q
"""
import copy
import sys
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from control.emergency_manager import EmergencyManager  # noqa: E402
from control.landing_controller import FAILURES, STATE_TABLE, S  # noqa: E402

CFG = yaml.safe_load(open(ROOT / "configs/emergency.yaml"))


def _mgr(trigger, clock, **over):
    cfg = copy.deepcopy(CFG)
    cfg["trigger"] = trigger
    for k, v in over.items():
        cfg[k].update(v)
    return EmergencyManager(cfg, clock=lambda: clock[0])


def test_no_trigger_before_start():
    clock = [0.0]
    m = _mgr("battery", clock)
    clock[0] = 1000
    assert not m.check()


def test_battery_trigger_time_is_reproducible():
    clock = [100.0]
    m = _mgr("battery", clock, battery={"start_pct": 60, "drain_pct_per_s": 2, "critical_pct": 40})
    m.start()
    clock[0] = 109.9
    assert not m.check()
    clock[0] = 110.1
    assert m.check() and "battery" in m.reason and abs(m.triggered_at - 110.1) < 1e-9
    clock[0] = 0.0          # latched
    assert m.check()


def test_timer_trigger():
    clock = [0.0]
    m = _mgr("timer", clock, timer={"after_s": 5})
    m.start()
    clock[0] = 4.9
    assert not m.check()
    clock[0] = 5.0
    assert m.check()


def test_manual_trigger(tmp_path):
    flag = tmp_path / "em"
    clock = [0.0]
    m = _mgr("manual", clock, manual={"flag_file": str(flag)})
    m.start()
    assert not m.check()
    flag.write_text("1")
    assert m.check() and "manual" in m.reason


def test_state_table_covers_nominal_states_and_failures_exist():
    nominal = [S.IDLE, S.NORMAL_FLIGHT, S.EMERGENCY_DETECTED, S.IMAGE_ACQUISITION,
               S.HAZARD_DETECTION, S.LANDING_SITE_PLANNING, S.TARGET_VALIDATION,
               S.NAVIGATION_TO_TARGET, S.LANDING]
    assert all(s in STATE_TABLE for s in nominal)
    assert {f.value for f in FAILURES} == {"PERCEPTION_FAILURE", "PLANNING_FAILURE",
                                           "NAVIGATION_FAILURE", "COMMUNICATION_FAILURE",
                                           "LANDING_FAILURE"}
