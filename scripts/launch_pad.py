#!/usr/bin/env python3
"""Choose and build the UAV's launch pad (SAR_UAV=px4).

A team launches from level ground: the pad goes on the NEAREST spot to the
UAV home (0, 0) where the ground under a PAD_M x PAD_M pad varies by at most
MAX_RELIEF_M (~10 deg), keeping CLEAR_M from every robot spawn point. Flat
worlds: the pad is at home. On 14 Nov the x500 spawned straight onto
Drakensberg's ~50-degree home slope, tipped over, and PX4 refused to arm.

The pad is a static level plate (top just above the highest ground under it)
on a pedestal down to the lowest ground, so it sits flush on a slope.

    python3 scripts/launch_pad.py WORLD OUT_DIR "15,0 30,0 -10,15 -25,-15"
    -> OUT_DIR/launch.json {x, y, z (pad top)}, OUT_DIR/launch_pad.sdf;
       prints "x y z"
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from site_ground import Ground          # noqa: E402

PAD_M = 2.4
MAX_RELIEF_M = 0.4
CLEAR_M = 4.0
SEARCH_M = 150.0


def relief(g, x, y):
    h = [g(x + dx, y + dy) for dx in np.linspace(-PAD_M / 2, PAD_M / 2, 7)
         for dy in np.linspace(-PAD_M / 2, PAD_M / 2, 7)]
    return min(h), max(h)


def main():
    world, out = sys.argv[1], Path(sys.argv[2])
    spawns = [tuple(map(float, p.split(","))) for p in (sys.argv[3].split() if len(sys.argv) > 3 else [])]
    g = Ground(world)
    best = None
    for r in np.arange(0.0, SEARCH_M, 1.0):
        n = max(1, int(2 * math.pi * r))
        for k in range(n):
            a = 2 * math.pi * k / n
            x, y = r * math.cos(a), r * math.sin(a)
            if any(math.hypot(x - sx, y - sy) < CLEAR_M for sx, sy in spawns):
                continue
            lo, hi = relief(g, x, y)
            if hi - lo <= MAX_RELIEF_M:
                best = (x, y, lo, hi)
                break
        if best:
            break
    if best is None:
        sys.exit(f"no level launch spot within {SEARCH_M:.0f} m of home")
    x, y, lo, hi = best
    top = hi + 0.05
    h = top - (lo - 0.3)
    out.mkdir(parents=True, exist_ok=True)
    (out / "launch.json").write_text(json.dumps(
        {"world": world, "x": round(x, 2), "y": round(y, 2), "z": round(top, 3),
         "home_ground_z": round(g(0.0, 0.0), 3), "dist_to_home_m": round(math.hypot(x, y), 1),
         "ground_relief_m": round(hi - lo, 2), "rule": f"nearest spot to home with <= {MAX_RELIEF_M} m "
         f"relief under a {PAD_M} m pad, {CLEAR_M} m clear of robot spawns"}, indent=2) + "\n")
    (out / "launch_pad.sdf").write_text(f"""<?xml version="1.0"?>
<sdf version="1.9">
  <model name="sar_launch_pad">
    <static>true</static>
    <link name="pad">
      <collision name="c"><pose>0 0 {-h / 2:.3f} 0 0 0</pose><geometry><box><size>{PAD_M} {PAD_M} {h:.3f}</size></box></geometry></collision>
      <visual name="pedestal"><pose>0 0 {-h / 2 - 0.01:.3f} 0 0 0</pose><geometry><box><size>{PAD_M - 0.1} {PAD_M - 0.1} {h - 0.02:.3f}</size></box></geometry>
        <material><ambient>0.25 0.25 0.25 1</ambient><diffuse>0.25 0.25 0.25 1</diffuse></material></visual>
      <visual name="plate"><pose>0 0 -0.01 0 0 0</pose><geometry><box><size>{PAD_M} {PAD_M} 0.02</size></box></geometry>
        <material><ambient>0.95 0.45 0.05 1</ambient><diffuse>0.95 0.45 0.05 1</diffuse></material></visual>
      <visual name="h_left"><pose>-0.45 0 0.001 0 0 0</pose><geometry><box><size>0.15 1.2 0.002</size></box></geometry>
        <material><ambient>1 1 1 1</ambient><diffuse>1 1 1 1</diffuse></material></visual>
      <visual name="h_right"><pose>0.45 0 0.001 0 0 0</pose><geometry><box><size>0.15 1.2 0.002</size></box></geometry>
        <material><ambient>1 1 1 1</ambient><diffuse>1 1 1 1</diffuse></material></visual>
      <visual name="h_bar"><pose>0 0 0.001 0 0 0</pose><geometry><box><size>0.9 0.15 0.002</size></box></geometry>
        <material><ambient>1 1 1 1</ambient><diffuse>1 1 1 1</diffuse></material></visual>
    </link>
  </model>
</sdf>
""")
    print(f"{x:.2f} {y:.2f} {top:.3f}")


if __name__ == "__main__":
    main()
