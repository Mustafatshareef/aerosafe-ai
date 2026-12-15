"""Offline logic tests for control/phase1_flight.py using a FAKE mavsdk.
These check the script's pass/fail decisions only. They are NOT flight evidence:
Phase 1 acceptance requires scripts/run_phase1_test.sh against real PX4 SITL.
Run: python tests/test_phase1_logic.py"""
import os, subprocess, sys, tempfile, pathlib

ROOT = pathlib.Path(__file__).resolve().parents[1]
FAKES = ROOT / "tests" / "fakes"

CASES = [  # scenario, expected exit code, expected failing step
    ("nominal", 0, None),
    ("arm_denied", 1, "arm"),
    ("never_lands", 1, "landing"),
    ("no_heartbeat", 1, "connect"),
]


def run(scen):
    with tempfile.TemporaryDirectory() as d:
        cfg = pathlib.Path(d) / "c.yaml"
        cfg.write_text(f"hover_duration_s: 2\nlog_dir: \"{d}\"\n"
                       "timeouts_s: {connect: 2, health: 2, takeoff: 10, landing: 3}\n")
        env = dict(os.environ, PYTHONPATH=str(FAKES), FAKE_SCENARIO=scen)
        p = subprocess.run([sys.executable, str(ROOT / "control" / "phase1_flight.py"),
                            "--config", str(cfg)], env=env, capture_output=True, text=True,
                           cwd=ROOT, timeout=60)
        return p.returncode, p.stdout


ok_all = True
for scen, code, bad in CASES:
    rc, out = run(scen)
    ok = rc == code and (bad is None or f"[FAIL] {bad}" in out)
    ok_all &= ok
    print(f"{'PASS' if ok else 'FAIL'}  scenario={scen:13s} exit={rc} (expected {code})")
    if not ok:
        print(out)
sys.exit(0 if ok_all else 1)
