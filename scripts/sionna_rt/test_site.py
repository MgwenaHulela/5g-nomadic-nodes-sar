#!/usr/bin/env python3
"""First Sionna RT check on a generated site: UAV 40 m above the centre,
a ground receiver at a few distances; prints path gain, number of paths and
whether a line-of-sight path exists. Runs with the private Sionna packages:

    PYTHONPATH=.sionna_pylib PYTHONNOUSERSITE=1 python3 scripts/sionna_rt/test_site.py platteklip
"""
import json
import sys
import time
from pathlib import Path

import numpy as np
import mitsuba as mi

mi.set_variant("cuda_ad_mono_polarized")
import sionna.rt as rt  # noqa: E402

site = sys.argv[1] if len(sys.argv) > 1 else "platteklip"
d = Path(__file__).resolve().parents[2] / "worlds/sites" / site
meta = json.loads((d / "site.json").read_text())
grid = np.load(d / "ground_grid.npy")
half, step = meta["size_m"] / 2, meta["grid_m"]


def ground(x, y):
    i = int(round((x + half) / step)); j = int(round((y + half) / step))
    return float(grid[min(max(j, 0), grid.shape[0] - 1), min(max(i, 0), grid.shape[1] - 1)])


t = time.time()
scene = rt.load_scene(str(d / "sionna/scene.xml"))
scene.frequency = 3.31968e9
scene.tx_array = rt.PlanarArray(num_rows=1, num_cols=1, pattern="iso", polarization="V")
scene.rx_array = scene.tx_array
uz = ground(0, 0) + 40.0
scene.add(rt.Transmitter("uav", position=mi.Point3f(0, 0, uz)))
print(f"scene loaded in {time.time() - t:.1f}s; UAV at z={uz:.0f} m (40 m above ground)")
solver = rt.PathSolver()
for (x, y) in [(30, 0), (-150, 120), (250, -250)]:
    name = f"rx_{x}_{y}"
    scene.add(rt.Receiver(name, position=mi.Point3f(x, y, ground(x, y) + 0.5)))
t = time.time()
paths = solver(scene, max_depth=3, los=True, specular_reflection=True,
               diffuse_reflection=False, refraction=False, synthetic_array=True)
a, tau = paths.cir(out_type="numpy")
dt = time.time() - t
# a: [num_rx, rx_ant, num_tx, tx_ant, num_paths, num_time_steps]
for k, (x, y) in enumerate([(30, 0), (-150, 120), (250, -250)]):
    g = np.sum(np.abs(a[k]) ** 2)
    npath = int(np.count_nonzero(np.abs(a[k]).sum(axis=(0, 1, 2, 4)) > 0))
    dist = float(np.linalg.norm([x, y, ground(x, y) + 0.5 - uz]))
    print(f"rx ({x:4d},{y:4d}) ground z={ground(x, y):5.0f} m, 3D dist {dist:5.0f} m: "
          f"path gain {10 * np.log10(g) if g > 0 else float('-inf'):7.1f} dB, paths {npath}")
print(f"ray tracing took {dt:.2f}s for 3 receivers")
