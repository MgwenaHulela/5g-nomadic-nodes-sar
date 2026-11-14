"""Geometry of a 3GPP world (sar_g3_*) for the channel: what a UAV->robot ray
crosses, computed from the SAME meshes Gazebo shows (worlds/g3/make_world.py
exports them), so the radio and the picture always agree.

  world_meta.json   buildings (id, kind, state, o2i model, footprint hull,
                    height, mesh file), tree crowns (cylinders), terrain grid
  obstacles/*.ply   each building's collision mesh, already in world frame

Per link it returns:
  blockers     buildings the ray passes through (other than the robot's own)
  indoor       the building the robot is inside, the distance from where the
               ray enters it to the robot (38.901 d_2D-in analogue, measured,
               not drawn at random), and its state/O2I model
  profile      terrain heights along the ray (for ITU-R P.526 Bullington)
  canopy_m     length of the ray inside tree crowns (ITU-R P.833)

Cheap 2D tests (segment vs footprint bounding box) pick candidate buildings;
only those are ray-cast exactly with trimesh.
"""
import json
import math
from pathlib import Path

import numpy as np
import trimesh

REPO = Path(__file__).resolve().parents[1]


def world_dir(world):
    return REPO / "worlds/g3" / world[len("sar_g3_"):]


class WorldGeom:
    def __init__(self, world):
        d = world_dir(world)
        self.meta = json.loads((d / "world_meta.json").read_text())
        self.buildings = []
        for b in self.meta["buildings"]:
            m = trimesh.load(d / b["mesh"], force="mesh", process=False)
            self.buildings.append(dict(b, mesh=m, hull=np.array(b["footprint"]),
                                       bb=np.array(b["bbox"])))     # [xmin, ymin, zmin, xmax, ymax, zmax]
        self.trees = self.meta.get("trees", [])
        self.grid = None
        if self.meta.get("terrain"):
            t = self.meta["terrain"]
            self.grid = np.load(d / t["grid"])
            self.half, self.step = t["size_m"] / 2.0, t["grid_m"]
        rooftops = [b["bbox"][5] - b["bbox"][2] for b in self.meta["buildings"]]
        self.rooftop_m = float(np.percentile(rooftops, 90)) if rooftops else 0.0

    # ── terrain ──────────────────────────────────────────────────────────
    def ground(self, x, y):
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

    def profile(self, a, b, step=5.0):
        d = math.dist(a[:2], b[:2])
        n = max(2, int(d / step) + 1)
        return [(t * d, self.ground(a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])))
                for t in np.linspace(0.0, 1.0, n)]

    # ── buildings ────────────────────────────────────────────────────────
    @staticmethod
    def _seg_hits_box2d(a, b, bb, pad=0.5):
        xmin, ymin, xmax, ymax = bb[0] - pad, bb[1] - pad, bb[3] + pad, bb[4] + pad
        t0, t1 = 0.0, 1.0
        for p, q, lo, hi in ((a[0], b[0] - a[0], xmin, xmax), (a[1], b[1] - a[1], ymin, ymax)):
            if abs(q) < 1e-12:
                if p < lo or p > hi:
                    return False
                continue
            u0, u1 = (lo - p) / q, (hi - p) / q
            t0, t1 = max(t0, min(u0, u1)), min(t1, max(u0, u1))
            if t0 > t1:
                return False
        return True

    @staticmethod
    def _inside_hull(p, hull):
        x, y = p[0], p[1]
        inside = False
        for (x1, y1), (x2, y2) in zip(hull, np.roll(hull, -1, axis=0)):
            if (y1 > y) != (y2 > y) and x < x1 + (y - y1) * (x2 - x1) / (y2 - y1):
                inside = not inside
        return inside

    def indoor_of(self, ue):
        for b in self.buildings:
            if b["bb"][2] - 0.5 <= ue[2] <= b["bb"][5] and self._inside_hull(ue, b["hull"]):
                return b
        return None

    def _ray_hits(self, b, a, ue):
        """Distances from a along a->ue at which the segment crosses the
        building's triangles (vectorised Moller-Trumbore; no rtree needed)."""
        a = np.asarray(a, float)
        v = np.asarray(ue, float) - a
        L = float(np.linalg.norm(v))
        if "tri" not in b:
            b["tri"] = b["mesh"].triangles.astype(np.float64)
        tri = b["tri"]
        e1, e2 = tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0]
        p = np.cross(v, e2)
        det = np.einsum("ij,ij->i", e1, p)
        ok = np.abs(det) > 1e-12
        inv = np.zeros_like(det)
        inv[ok] = 1.0 / det[ok]
        s = a - tri[:, 0]
        u = np.einsum("ij,ij->i", s, p) * inv
        q = np.cross(s, e1)
        w = (q @ v) * inv
        t = np.einsum("ij,ij->i", e2, q) * inv
        hit = ok & (u >= 0) & (w >= 0) & (u + w <= 1) & (t > 0) & (t < 1)
        return sorted(t[hit] * L)

    def link(self, uav, ue):
        """Everything the channel needs about one UAV->robot link."""
        uav = [float(v) for v in uav]
        ue = [float(v) for v in ue]
        own = self.indoor_of(ue)
        blockers, indoor = [], None
        for b in self.buildings:
            if not self._seg_hits_box2d(uav, ue, b["bb"]):
                continue
            if b is own:
                hits = self._ray_hits(b, uav, ue)
                entry = hits[0] if hits else math.dist(uav, ue)
                indoor = {"id": b["id"], "state": b["state"], "o2i": b["o2i"],
                          "d_in_m": max(0.0, math.dist(uav, ue) - entry)}
                continue
            if self._ray_hits(b, uav, ue):
                blockers.append(b["id"])
        if own is not None and indoor is None:
            indoor = {"id": own["id"], "state": own["state"], "o2i": own["o2i"], "d_in_m": 0.0}
        return {"blockers": blockers, "indoor": indoor,
                "profile": self.profile(uav, ue) if self.grid is not None else None,
                "canopy_m": self.canopy_depth(uav, ue)}

    # ── vegetation ───────────────────────────────────────────────────────
    def canopy_depth(self, a, b, step=1.0):
        if not self.trees:
            return 0.0
        a, b = np.asarray(a, float), np.asarray(b, float)
        n = max(2, int(np.linalg.norm(b - a) / step))
        pts = a + np.linspace(0, 1, n)[:, None] * (b - a)
        inside = np.zeros(n, bool)
        for t in self.trees:            # crown = vertical cylinder
            near = (np.hypot(pts[:, 0] - t["x"], pts[:, 1] - t["y"]) <= t["r"])
            inside |= near & (pts[:, 2] >= t["z0"]) & (pts[:, 2] <= t["z1"])
        return float(inside.sum() * np.linalg.norm(b - a) / n)
