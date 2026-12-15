#!/usr/bin/env python3
"""AeroSafe AI v3 - make some players walk back and forth on the pitch.

Moves the "Walking person" players with gz set_pose a few times per second,
so the drone has to deal with people who change place (a landing spot that was
free can become blocked). Stops by itself when Gazebo is gone.
Run with system python3:  python3 scripts/walk_people.py &
"""
import math
import subprocess
import time

# name: (start x, start y, end x, end y, speed m/s)  -- Gazebo world coordinates
WALKERS = {
    "person_1": (12.0, -4.0, 12.0, 3.0, 0.8),    # crosses in front of the free patch
    "person_5": (20.0, -3.0, 24.0, -6.0, 0.7),
    "person_3": (14.0, 6.5, 19.0, 6.5, 0.6),
}
RATE = 4.0   # pose updates per second


def set_pose(name, x, y, yaw):
    q = yaw / 2.0
    req = (f'name: "{name}", position: {{x: {x:.3f}, y: {y:.3f}, z: 0}}, '
           f'orientation: {{z: {math.sin(q):.4f}, w: {math.cos(q):.4f}}}')
    r = subprocess.run(["gz", "service", "-s", "/world/default/set_pose",
                        "--reqtype", "gz.msgs.Pose", "--reptype", "gz.msgs.Boolean",
                        "--timeout", "300", "--req", req],
                       capture_output=True, text=True)
    return "true" in r.stdout


def main():
    t0 = time.time()
    fails = 0
    print("Walkers running:", ", ".join(WALKERS))
    while fails < 20:
        t = time.time() - t0
        ok_any = False
        for name, (x0, y0, x1, y1, v) in WALKERS.items():
            length = math.hypot(x1 - x0, y1 - y0)
            period = 2 * length / v
            ph = (t % period) / period            # 0..1 there and back
            f = ph * 2 if ph < 0.5 else 2 - ph * 2
            x, y = x0 + f * (x1 - x0), y0 + f * (y1 - y0)
            dx, dy = (x1 - x0, y1 - y0) if ph < 0.5 else (x0 - x1, y0 - y1)
            # spawned with yaw 90 deg, person_1 faces +x (seen from behind by the drone),
            # so a model faces its walking direction with yaw = heading + 90 deg
            yaw = math.atan2(dy, dx) + math.pi / 2
            ok_any |= set_pose(name, x, y, yaw)
        fails = 0 if ok_any else fails + 1
        time.sleep(max(0.0, 1.0 / RATE - 0.05))
    print("Gazebo not answering -> walkers stopped.")


if __name__ == "__main__":
    main()
