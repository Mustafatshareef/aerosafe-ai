#!/usr/bin/env python3
"""AeroSafe AI v2 - playground scene for the emergency-landing demo.

Drone starts at (0,0) facing +x. Scene (Gazebo world coordinates, metres):
  - green football pitch x 5..35, y -12..12 with white lines and a goal at the far end
  - players and spectators (3 Fuel people models; "Male visitor" is not used:
    its mesh origin is at the hips, so it spawns half under the ground)
  - a ball, a bench and trees (objects YOLO does NOT know -> found by depth)
  - the player at (12,-1) is in the drone's path: the drone stops ~5 m before him
  - ONE free patch is left around (16, 1.5): every person/object is >= 3.8 m away
Run with system python3 (no venv needed):  python3 scripts/spawn_playground.py
"""
import math
import subprocess

FUEL = "https://fuel.gazebosim.org/1.0/OpenRobotics/models/"


def call(req):
    r = subprocess.run(
        ["gz", "service", "-s", "/world/default/create",
         "--reqtype", "gz.msgs.EntityFactory", "--reptype", "gz.msgs.Boolean",
         "--timeout", "15000", "--req", req],
        capture_output=True, text=True)
    return "true" in r.stdout


def pose(x, y, z=0.0, yaw_deg=0.0):
    q = math.radians(yaw_deg) / 2
    return (f"pose: {{position: {{x: {x}, y: {y}, z: {z}}}, "
            f"orientation: {{z: {math.sin(q):.4f}, w: {math.cos(q):.4f}}}}}")


def fuel(name, model, x, y, yaw=0.0, owner_url=FUEL):
    url = owner_url + model.replace(" ", "%20")
    ok = call(f'sdf_filename: "{url}", name: "{name}", {pose(x, y, 0, yaw)}')
    print(f"{'ok ' if ok else 'FAIL'} {name:12s} {model}")


def box(name, x, y, sx, sy, sz, rgb, z=None):
    """visual-only box (no collision, so it never touches the drone's physics)"""
    z = sz / 2 if z is None else z
    r, g, b = rgb
    sdf = (f"<sdf version='1.9'><model name='{name}'><static>true</static>"
           f"<link name='l'><visual name='v'><geometry><box><size>{sx} {sy} {sz}</size></box></geometry>"
           f"<material><ambient>{r} {g} {b} 1</ambient><diffuse>{r} {g} {b} 1</diffuse></material>"
           f"</visual></link></model></sdf>")
    ok = call(f'sdf: "{sdf}", {pose(x, y, z)}')
    print(f"{'ok ' if ok else 'FAIL'} {name}")


# 1) the player in the drone's path first (he decides where the drone stops)
fuel("person_1", "Walking person", 12, -1, yaw=90)

# 2) pitch
GREEN, WHITE = (0.18, 0.55, 0.20), (0.95, 0.95, 0.95)
box("pitch", 20, 0, 30, 24, 0.01, GREEN)
for n, (x, y, sx, sy) in enumerate([(20, 12, 30, 0.12), (20, -12, 30, 0.12),
                                     (5, 0, 0.12, 24), (35, 0, 0.12, 24),
                                     (27, 0, 0.12, 24)]):
    box(f"line_{n}", x, y, sx, sy, 0.012, WHITE)
# goal at the far end (posts + crossbar)
box("goal_l", 35, -3.6, 0.12, 0.12, 2.4, WHITE)
box("goal_r", 35, 3.6, 0.12, 0.12, 2.4, WHITE)
box("goal_bar", 35, 0, 0.12, 7.3, 0.12, WHITE, z=2.4)

# 3) players on the pitch (free patch around (16, 1.5) is left empty)
fuel("person_2", "Standing person", 16, -3.5, yaw=180)
fuel("person_3", "Walking person", 16, 6.5, yaw=-90)
fuel("person_4", "Casual female", 20.5, 1.5, yaw=200)
fuel("person_5", "Walking person", 20, -3, yaw=150)
fuel("person_6", "Standing person", 19.5, 5.5, yaw=220)
fuel("person_7", "Standing person", 25, -6, yaw=120)
fuel("person_8", "Casual female", 26, 4, yaw=180)

# 4) things YOLO does not know (found by the depth flatness check)
fuel("ball", "red_ball_10in", 14, -1.8, owner_url="https://fuel.gazebosim.org/1.0/makerspet/models/")
fuel("bench_1", "FoodCourtBenchLong", 18, -2.5, yaw=90)

# 5) spectators and trees along the side line (outside the drone's view)
fuel("bench_2", "FoodCourtBenchLong", 15, 13.5)
fuel("bench_3", "FoodCourtBenchLong", 24, 13.5)
fuel("fan_1", "Casual female", 13, 13.5, yaw=-90)
fuel("fan_2", "Walking person", 22, 13.8, yaw=-90)
fuel("tree_1", "Oak tree", 10, -15)
fuel("tree_2", "Pine Tree", 22, -15)
fuel("tree_3", "Oak tree", 32, 15)

print("Playground ready. Free landing patch around x=16, y=1.5.")
