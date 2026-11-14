"""Ground height for real-terrain sites (worlds/sites/<name>, upgrade 5).

The stack works in heights ABOVE GROUND (robot ground offset, UAV 40 m, the
planner's altitude band). On a flat world ground is 0 everywhere; on a site
world (SAR_WORLD = sar_site_<name>) it comes from the site's elevation grid,
in the same frame as the Gazebo meshes and the Sionna scene. Convert only at
the boundaries: absolute z = above-ground z + ground_z(x, y).

    python3 scripts/site_ground.py sar_site_platteklip 0 0     # prints ground z
"""
import json
import math
import os
import sys
from pathlib import Path

import numpy as np

_REPO = Path(__file__).resolve().parent.parent


class Ground:
    def __init__(self, world):
        self.site = None
        self.grid = None
        d = None
        if world.startswith("sar_site_"):
            self.site = world[len("sar_site_"):]
            d = _REPO / "worlds/sites" / self.site
        elif world.startswith("sar_g3_") and (_REPO / "worlds/g3" / world[7:] / "site.json").exists():
            self.site = world[7:]                       # 3GPP world with terrain (hilly)
            d = _REPO / "worlds/g3" / self.site
        if d is not None:
            meta = json.loads((d / "site.json").read_text())
            self.grid = np.load(d / "ground_grid.npy")
            self.half, self.step = meta["size_m"] / 2.0, meta["grid_m"]

    def __call__(self, x, y):
        """Ground z at (x, y), bilinear on the site grid; 0 on flat worlds."""
        if self.grid is None:
            return 0.0
        n = self.grid.shape[0]
        fx = min(max((x + self.half) / self.step, 0.0), n - 1.001)
        fy = min(max((y + self.half) / self.step, 0.0), n - 1.001)
        i, j = int(fx), int(fy)
        ux, uy = fx - i, fy - j
        g = self.grid
        return float((1 - ux) * (1 - uy) * g[j, i] + ux * (1 - uy) * g[j, i + 1]
                     + (1 - ux) * uy * g[j + 1, i] + ux * uy * g[j + 1, i + 1])


ground_z = Ground(os.environ.get("SAR_WORLD", "sar_open_field"))

if __name__ == "__main__":
    g = Ground(sys.argv[1])
    print(f"{g(float(sys.argv[2]), float(sys.argv[3])):.2f}")
