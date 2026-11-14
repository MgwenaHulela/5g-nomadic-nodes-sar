#!/usr/bin/env python3
"""Place each site's PORTABLE ground station where a rescue team would set it up.

The DU flies on the UAV. The CU, the 5G core and the command post are a
portable kit the team carries in (rugged case, tripod mast with a tracking
panel antenna, satellite terminal for backhaul); F1 runs over a UAV-to-ground
radio (scripts/midhaul.py). Placement follows the deployment:

  1. access point: the team arrives at the nearest drivable OSM road point
     inside the site; if no road lies in the site (Drakensberg), at the site
     edge on the bearing to the nearest road within 5 km (they walk in from it)
  2. they walk the straight line from the access point towards the UAV home
  3. they set up at the FIRST point on that walk with terrain line of sight
     (DEM) to the UAV's hover position (home, HOVER_AGL_M above ground) and a
     local slope a tripod stands on (<= MAX_SETUP_SLOPE_DEG)

Writes worlds/sites/<site>/ground_station.json.

    python3 worlds/sites/ground_station.py [platteklip drakensberg ...]
"""
import json
import math
import sys
import time
from pathlib import Path

import numpy as np
import requests

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[1] / "scripts"))
from site_ground import Ground                      # noqa: E402

UA = {"User-Agent": "sar-sim-research/1.0"}
# Roads a team's vehicle can reach. Footpaths, steps and tracks graded
# for walking only are excluded; 'track' (gravel/forestry roads) is allowed.
DRIVABLE = ("motorway|trunk|primary|secondary|tertiary|unclassified|residential|"
            "service|track|living_street|road")
MARGIN_M = 20.0


def enu(lat, lon, lat0, lon0):
    return ((lon - lon0) * 111320.0 * math.cos(math.radians(lat0)), (lat - lat0) * 110540.0)


def roads(lat0, lon0, half):
    dlat = half / 110540.0
    dlon = half / (111320.0 * math.cos(math.radians(lat0)))
    bbox = f"{lat0 - dlat},{lon0 - dlon},{lat0 + dlat},{lon0 + dlon}"
    q = f'[out:json][timeout:90];way["highway"~"^({DRIVABLE})$"]({bbox});out geom tags;'
    for attempt in range(4):
        r = requests.post("https://overpass-api.de/api/interpreter", data={"data": q},
                          headers=UA, timeout=120)
        if r.status_code == 200:
            return r.json()["elements"]
        time.sleep(5 * (attempt + 1))
    r.raise_for_status()


def nearest_road(lat0, lon0, half, limit):
    """Nearest drivable road point within `limit` m of home (0, 0)."""
    best = None
    for w in roads(lat0, lon0, max(half, limit)):
        pts = [enu(p["lat"], p["lon"], lat0, lon0) for p in w.get("geometry", [])]
        for (x1, y1), (x2, y2) in zip(pts, pts[1:]):
            n = max(1, int(math.hypot(x2 - x1, y2 - y1) / 2.0))
            for t in np.linspace(0, 1, n + 1):
                x, y = x1 + t * (x2 - x1), y1 + t * (y2 - y1)
                if max(abs(x), abs(y)) > limit:
                    continue
                r = math.hypot(x, y)
                if best is None or r < best[0]:
                    best = (r, x, y, w["tags"])
    return best


HOVER_AGL_M = 40.0          # the UAV's hover height above home (SAR_PX4_ALT default)
MAST_M = 3.0                # tripod mast of the portable kit [VERIFY]; midhaul.py MAST_M
MAX_SETUP_SLOPE_DEG = 25.0  # a tripod and case need near-level ground [VERIFY]
WALK_STEP_M = 2.0


def los(g, a, b, step=2.0):
    """Terrain line of sight between two 3D points over the site DEM."""
    n = max(2, int(math.dist(a, b) / step))
    for t in np.linspace(0, 1, n)[1:-1]:
        x, y, z = (a[i] + t * (b[i] - a[i]) for i in range(3))
        if g(x, y) > z:
            return False
    return True


def slope_deg(g, x, y, d=2.0):
    gx = (g(x + d, y) - g(x - d, y)) / (2 * d)
    gy = (g(x, y + d) - g(x, y - d)) / (2 * d)
    return math.degrees(math.atan(math.hypot(gx, gy)))


def place(site):
    d = HERE / site
    meta = json.loads((d / "site.json").read_text())
    lat0, lon0, half = meta["lat0"], meta["lon0"], meta["size_m"] / 2
    g = Ground(meta["world"])
    home_z = g(0.0, 0.0)
    hover = (0.0, 0.0, home_z + HOVER_AGL_M)

    best = nearest_road(lat0, lon0, half, half - MARGIN_M)
    if best is not None:
        r, ax, ay, tags = best
        access = {"kind": "road in site", "highway": tags.get("highway"), "name": tags.get("name"),
                  "dist_to_home_m": round(r, 1)}
    else:
        far = nearest_road(lat0, lon0, half, 5000.0)
        if far is None:
            raise SystemExit(f"{site}: no drivable road within 5 km")
        r, fx, fy, tags = far
        k = (half - MARGIN_M) / max(abs(fx), abs(fy))          # site edge on that bearing
        ax, ay = fx * k, fy * k
        access = {"kind": "site edge towards nearest road", "highway": tags.get("highway"),
                  "name": tags.get("name"), "road_dist_to_home_m": round(r, 1)}

    walk = math.hypot(ax, ay)
    chosen = None
    for i in range(int(walk / WALK_STEP_M) + 1):
        t = 1.0 - i * WALK_STEP_M / walk if walk > 0 else 0.0
        x, y = ax * t, ay * t
        ant = (x, y, g(x, y) + MAST_M)
        if slope_deg(g, x, y) <= MAX_SETUP_SLOPE_DEG and los(g, ant, hover):
            chosen = (x, y, i * WALK_STEP_M)
            break
    if chosen is None:
        raise SystemExit(f"{site}: no point with line of sight to the hover position on the walk-in")
    x, y, walked = chosen
    out = {
        "site": site, "road_in_site": True, "kit": "portable", "x": round(x, 1), "y": round(y, 1),
        "ground_z": round(g(x, y), 2), "mast_m": MAST_M,
        "dist_to_home_m": round(math.hypot(x, y), 1), "height_vs_home_m": round(g(x, y) - home_z, 1),
        "walked_in_m": round(walked, 1), "setup_slope_deg": round(slope_deg(g, x, y), 1),
        "lat": round(lat0 + y / 110540.0, 6),
        "lon": round(lon0 + x / (111320.0 * math.cos(math.radians(lat0))), 6),
        "access": access,
        "rule": ("portable kit: walk from the access point towards home, set up at the first point "
                 f"with DEM line of sight to the hover point ({HOVER_AGL_M:.0f} m above home) and "
                 f"slope <= {MAX_SETUP_SLOPE_DEG:.0f} deg"),
        "source": "Overpass API, (c) OpenStreetMap contributors, ODbL; DEM from site.json",
        "created_utc": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()),
    }
    (d / "ground_station.json").write_text(json.dumps(out, indent=2) + "\n")
    return out


if __name__ == "__main__":
    for s in sys.argv[1:] or ["platteklip", "drakensberg", "knysna", "durban"]:
        o = place(s)
        print(f"{s:12s} ({o['x']:7.1f}, {o['y']:7.1f}) {o['dist_to_home_m']:6.1f} m from home, "
              f"{o['height_vs_home_m']:+6.1f} m vs home, walked {o['walked_in_m']:5.1f} m, "
              f"slope {o['setup_slope_deg']:4.1f} deg; access: {o['access']['kind']} "
              f"({o['access']['highway']} '{o['access']['name']}')")
