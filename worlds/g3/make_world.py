#!/usr/bin/env python3
"""Build the 3GPP worlds (sar_g3_<name>) from Fuel models (14 Nov 2026).

One world per row of the governing table (scripts/channel3gpp.py):

  rural    flat farmland: farmsteads, oak stands, a pole line       RMa
  urban    a town grid around a plaza, with damaged and collapsed
           buildings and victims inside them (row 4)                UMa/UMi + O2I
  hilly    procedural ridges and valleys, pines, boulders           RMa + P.526
  forest   dense mixed oak/pine forest around a small clearing      RMa + P.833

For each it writes worlds/g3/<name>/:
  sar_g3_<name>.sdf     the Gazebo world (Fuel includes + local wrappers)
  world_meta.json       what the channel needs: buildings (footprint, bbox,
                        state, O2I model, mesh), tree crowns, terrain grid,
                        victims, the scenario
  obstacles/b<i>.ply    each building's collision mesh in world frame
  site.json + ground_grid.npy (hilly only) so site_ground.Ground works
  terrain.obj (hilly)

Fuel models must be cached first (gz fuel download ...); licences are CC0 or
CC BY 4.0 (see CREDITS.md written alongside).

    python3 worlds/g3/make_world.py rural urban hilly forest
"""
import json
import urllib.parse
import logging
import math
import random
import sys
from pathlib import Path

import numpy as np
import trimesh

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from fuel_mesh import collision_mesh, model_dir, FUEL_URL          # noqa: E402

logging.disable(logging.WARNING)


def fuel_uri(name):
    """Versioned Fuel URL of the CACHED copy: resolves offline (stack
    namespaces have no internet; an unversioned URL makes gz ask the server
    for the latest version and fail) and pins the world to that version.
    Models whose only material is an OGRE-1 script get a PBR wrapper instead
    (see _pbr_wrapper): those rendered black."""
    w = _pbr_wrapper(name)
    return w or f"{FUEL_URL}{urllib.parse.quote(name)}/{model_dir(name).name}"


def _pbr_wrapper(name):
    """House 1-3 and Gas Station carry only <script> materials whose texture
    the script names by bare file name in a folder given as an https URL;
    gz does not resolve that to the cache, so they render black in OGRE 1
    and 2. Write models/sar_fuel_<slug>/ = the same model.sdf with each
    script material replaced by a PBR albedo map (the same texture, copied
    in). Meshes stay the versioned Fuel URLs. Returns model:// or None."""
    import re
    import shutil
    mdir = model_dir(name)
    sdf = (mdir / "model.sdf").read_text()
    if "<script>" not in sdf or "<pbr>" in sdf:
        return None
    scripts = {}
    for f in (mdir / "materials/scripts").glob("*.material"):
        for mname, body in re.findall(r"material\s+(\S+)\s*\{(.*?)\n\}", f.read_text(), re.S):
            t = re.search(r"texture\s+(\S+)", body)
            if t:
                scripts[mname] = t.group(1)
    slug = "sar_fuel_" + re.sub(r"[^a-z0-9]+", "_", name.lower()).strip("_")
    out = MODELS / slug
    (out / "textures").mkdir(parents=True, exist_ok=True)

    def repl(m):
        n = re.search(r"<name>([^<]+)</name>", m.group(0))
        tex = scripts.get(n.group(1).strip()) if n else None
        if not tex or not (mdir / "materials/textures" / tex).exists():
            return m.group(0)
        shutil.copy(mdir / "materials/textures" / tex, out / "textures" / tex)
        return (f"<material><diffuse>1 1 1 1</diffuse><pbr><metal><albedo_map>"
                f"model://{slug}/textures/{tex}</albedo_map><roughness>0.9</roughness>"
                f"<metalness>0.0</metalness></metal></pbr></material>")
    new_sdf = re.sub(r"<material>.*?</material>", repl, sdf, flags=re.S)
    new_sdf = re.sub(r'<model name="[^"]*"', f'<model name="{slug}"', new_sdf, count=1)
    (out / "model.sdf").write_text(new_sdf)
    (out / "model.config").write_text(
        f'<?xml version="1.0"?><model><name>{slug}</name><version>1.0</version>'
        f'<sdf version="1.9">model.sdf</sdf><description>Fuel "{name}" (OpenRobotics) with its OGRE-1 '
        f"script material replaced by a PBR albedo map (worlds/g3/make_world.py).</description></model>\n")
    return f"model://{slug}"
RUNTIME_ROOT = Path.home() / "sar_sim"          # space-free path (OAI/gz safe)
MODELS = HERE.parents[1] / "models"
CLEAR_R = 45.0          # plaza / clearing around home: UAV pad, robot spawns
ROBOT_SPAWNS = [(15, 0), (30, 0), (-10, 15), (-25, -15)]

# 38.901 O2I class per building model [VERIFY: assumption by building type]
O2I = {"Apartment": "high", "Office Building": "high", "School": "high",
       "Fire Station": "low", "Police station": "low", "House 1": "low", "House 2": "low",
       "House 3": "low", "Law office": "high", "Post office": "low", "Gas Station": "low",
       "Collapsed House": "low", "Collapsed Fire Station": "low",
       "Collapsed police station": "low", "Collapsed industrial building": "high"}

HEADER = """<?xml version="1.0"?>
<!-- Generated by worlds/g3/make_world.py — do not edit by hand. -->
<sdf version="1.9">
  <world name="{world}">
    <physics name="1ms" type="ignored">
      <max_step_size>0.001</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>
    <magnetic_field>6.0e-06 2.3e-05 -4.2e-05</magnetic_field>
    <spherical_coordinates>
      <surface_model>EARTH_WGS84</surface_model>
      <world_frame_orientation>ENU</world_frame_orientation>
      <latitude_deg>-33.9575</latitude_deg>
      <longitude_deg>18.4607</longitude_deg>
      <elevation>100</elevation>
      <heading_deg>0</heading_deg>
    </spherical_coordinates>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"></plugin>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"></plugin>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"></plugin>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"></plugin>
    <plugin filename="gz-sim-magnetometer-system" name="gz::sim::systems::Magnetometer"></plugin>
    <plugin filename="gz-sim-air-pressure-system" name="gz::sim::systems::AirPressure"></plugin>
    <plugin filename="gz-sim-navsat-system" name="gz::sim::systems::NavSat"></plugin>
    <scene>
      <ambient>0.55 0.55 0.55 1</ambient>
      <background>0.62 0.75 0.88 1</background>
      <sky></sky>
      <shadows>true</shadows>
    </scene>
    <light type="directional" name="sun">
      <cast_shadows>true</cast_shadows>
      <pose>0 0 200 0 0 0</pose>
      <diffuse>0.95 0.92 0.85 1</diffuse>
      <specular>0.3 0.3 0.3 1</specular>
      <direction>-0.45 0.25 -0.85</direction>
    </light>
"""

FLAT_GROUND = """    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <collision name="collision"><geometry><plane><normal>0 0 1</normal><size>{s} {s}</size></plane></geometry>
          <surface><friction><ode><mu>0.9</mu><mu2>0.9</mu2></ode></friction></surface></collision>
        <visual name="visual"><geometry><plane><normal>0 0 1</normal><size>{s} {s}</size></plane></geometry>
          <material><ambient>{c}</ambient><diffuse>{c}</diffuse><specular>0.05 0.05 0.05 1</specular></material></visual>
      </link>
    </model>
"""


# ── tree wrappers: Fuel visuals scaled to real heights, trunk-only collision ──
def tree_model(kind, height):
    """Write models/sar_tree_<kind>_<h>/ and return (model name, crown spec fn)."""
    src = {"oak": "Oak tree", "pine": "Pine Tree"}[kind]
    m = collision_mesh(src)
    s = height / m.bounds[1][2]
    name = f"sar_tree_{kind}_{int(height)}"
    d = MODELS / name
    d.mkdir(parents=True, exist_ok=True)
    sdf = (model_dir(src) / "model.sdf").read_text()
    import re
    body = re.search(r"<link.*</link>", sdf, re.S).group(0)
    body = re.sub(r"<collision.*?</collision>", "", body, flags=re.S)
    body = re.sub(r"(<mesh>\s*<uri>[^<]*</uri>)", rf"\1<scale>{s:.3f} {s:.3f} {s:.3f}</scale>", body)
    trunk_r = 0.25 if kind == "pine" else 0.4
    trunk = (f"<collision name='trunk'><pose>0 0 {height * 0.2:.2f} 0 0 0</pose><geometry><cylinder>"
             f"<radius>{trunk_r}</radius><length>{height * 0.4:.2f}</length></cylinder></geometry></collision>")
    body = body.replace("</link>", trunk + "</link>", 1)
    (d / "model.sdf").write_text(f'<?xml version="1.0"?>\n<sdf version="1.9"><model name="{name}">'
                                 f"<static>true</static>{body}</model></sdf>\n")
    (d / "model.config").write_text(
        f'<?xml version="1.0"?><model><name>{name}</name><version>1.0</version><sdf version="1.9">model.sdf</sdf>'
        f"<description>Fuel '{src}' (OpenRobotics, CC0) scaled to {height:.0f} m, trunk-only collision "
        f"(worlds/g3/make_world.py).</description></model>\n")
    lo, hi = m.bounds * s
    crown_r = 0.5 * max(hi[0] - lo[0], hi[1] - lo[1]) * 0.85
    z0 = height * (0.30 if kind == "pine" else 0.35)
    return name, crown_r, z0


class World:
    def __init__(self, name, scenario, size_m, seed):
        self.name, self.world = name, f"sar_g3_{name}"
        self.dir = HERE / name
        (self.dir / "obstacles").mkdir(parents=True, exist_ok=True)
        self.scenario, self.size = scenario, size_m
        self.rng = random.Random(seed)
        self.sdf = [HEADER.format(world=self.world)]
        self.buildings, self.trees, self.victims, self.props = [], [], [], []
        self.taken = []                     # (x, y, r) footprints already used
        self.ground = lambda x, y: 0.0
        self.terrain = None

    def free(self, x, y, r):
        if math.hypot(x, y) < CLEAR_R + r:
            return False
        if max(abs(x), abs(y)) > self.size / 2 - r - 5:
            return False
        return all(math.hypot(x - a, y - b) > r + c for a, b, c in self.taken)

    def include(self, uri, name, x, y, z=None, yaw=0.0):
        z = self.ground(x, y) if z is None else z
        self.sdf.append(f"    <include><uri>{uri}</uri><name>{name}</name>"
                        f"<pose>{x:.2f} {y:.2f} {z:.2f} 0 0 {yaw:.4f}</pose><static>true</static></include>\n")

    def building(self, model, x, y, yaw, state="intact"):
        i = len(self.buildings)
        m = collision_mesh(model)
        z = self.ground(x, y)
        T = trimesh.transformations.compose_matrix(angles=(0, 0, yaw), translate=(x, y, z))
        m.apply_transform(T)
        mesh_file = f"obstacles/b{i}.ply"
        m.export(self.dir / mesh_file)
        hull = trimesh.path.polygons.projected(m, normal=[0, 0, 1]) if False else None
        pts = m.vertices[:, :2]
        from scipy.spatial import ConvexHull
        hv = pts[ConvexHull(pts).vertices]
        self.buildings.append({"id": f"b{i}", "model": model, "state": state, "o2i": O2I.get(model, "low"),
                               "x": round(x, 2), "y": round(y, 2), "yaw": round(yaw, 4),
                               "footprint": hv.round(2).tolist(), "bbox": np.concatenate(m.bounds).round(2).tolist(),
                               "mesh": mesh_file})
        self.include(fuel_uri(model), f"b{i}_{model.lower().replace(' ', '_')}", x, y, z, yaw)
        self.taken.append((x, y, 0.5 * float(np.max(m.extents[:2]))))
        return self.buildings[-1]

    def tree(self, kind, height, x, y):
        name, r, z0 = self._trees.setdefault((kind, height), tree_model(kind, height))
        g = self.ground(x, y)
        self.trees.append({"x": round(x, 2), "y": round(y, 2), "r": round(r, 2),
                           "z0": round(g + z0, 2), "z1": round(g + height, 2),
                           "_model": name, "_g": g, "_yaw": self.rng.uniform(0, 2 * math.pi)})
        self.taken.append((x, y, 0.6))

    tree_collisions = True          # forest: False (kinematic units, see forest())

    def tree_tiles(self, tile_m=50.0):
        """Trees BAKED into one textured mesh per tile and part (crown /
        bark): ~2 visuals per 50 m tile instead of 2 per tree. One model per
        tree made gz allocate 15.7 GB for the 4553-tree forest (OOM-killed);
        one visual per tree still ran it at a real-time factor of 0.26 —
        gz's per-entity overhead, not the meshes or physics, dominated
        (14 Nov). The material blocks are the Fuel trees' own (albedo
        texture, double-sided), so the look is unchanged. Trunk cylinders
        (collision) stay per tree unless tree_collisions is False."""
        import re
        tiles = {}
        for t in self.trees:
            tiles.setdefault((int(t["x"] // tile_m), int(t["y"] // tile_m)), []).append(t)
        (self.dir / "tiles").mkdir(exist_ok=True)
        for f in (self.dir / "tiles").glob("*.obj"):
            f.unlink()
        for (i, j), ts in tiles.items():
            buf = {}                                     # (kind, part) -> [verts, uvs, normals, faces]
            cols = []
            for k, t in enumerate(ts):
                kind = "pine" if "pine" in t["_model"] else "oak"
                parts, raw_h = _tree_parts(kind)
                height = t["z1"] - t["_g"]
                sc = height / raw_h
                c, s_ = math.cos(t["_yaw"]), math.sin(t["_yaw"])
                R = np.array([[c, -s_, 0], [s_, c, 0], [0, 0, 1]])
                for part, (V, UV, N, F) in parts.items():
                    b = buf.setdefault((kind, part), [[], [], [], [], 0])
                    b[0].append((V * sc) @ R.T + [t["x"], t["y"], t["_g"]])
                    b[1].append(UV)
                    b[2].append(N @ R.T)
                    b[3].append(F + b[4])
                    b[4] += len(V)
                if self.tree_collisions:
                    r = 0.25 if kind == "pine" else 0.4
                    cols.append(f"<collision name='t{k}c'><pose>{t['x']:.2f} {t['y']:.2f} "
                                f"{t['_g'] + height * 0.2:.2f} 0 0 0</pose><geometry><cylinder><radius>{r}"
                                f"</radius><length>{height * 0.4:.2f}</length></cylinder></geometry></collision>")
            vis = []
            for (kind, part), (Vs, UVs, Ns, Fs, _) in buf.items():
                fn = f"tiles/t_{i}_{j}_{kind}_{part}.obj"
                _write_obj(self.dir / fn, np.vstack(Vs), np.vstack(UVs), np.vstack(Ns), np.vstack(Fs))
                uri = RUNTIME_ROOT / "worlds/g3" / self.name / fn
                vis.append(f"<visual name='{kind}_{part}'><geometry><mesh><uri>{uri}</uri></mesh></geometry>"
                           f"{_tree_material(kind, part)}</visual>")
            self.sdf.append(f"    <model name='trees_{i}_{j}'><static>true</static><link name='l'>"
                            + "".join(vis) + "".join(cols) + "</link></model>\n")
        for t in self.trees:
            for k in ("_model", "_g", "_yaw"):
                t.pop(k, None)
        return len(tiles)

    def prop(self, model, x, y, yaw=0.0, r=2.0):
        self.include(fuel_uri(model), f"p{len(self.props)}", x, y, None, yaw)
        self.props.append({"model": model, "x": round(x, 2), "y": round(y, 2)})
        self.taken.append((x, y, r))

    def victim(self, b, sitting=False):
        """A casualty inside building b (thermal/camera target)."""
        x, y = b["x"] + self.rng.uniform(-2, 2), b["y"] + self.rng.uniform(-2, 2)
        # not "Rescue Randy Sitting": it nests a SubT detector by unversioned URL
        model = "Rescue Randy"
        self.include(fuel_uri(model), f"victim{len(self.victims)}", x, y, None, self.rng.uniform(0, 6.28))
        self.victims.append({"x": round(x, 2), "y": round(y, 2), "building": b["id"]})

    _trees = {}
    access_y = 0.0                  # urban: walk in along a street

    def place_ground_station(self, mast=3.0, hover_agl=40.0):
        """Portable kit: walk in from the west edge towards home, set up at the
        first free spot with a clear line (no building, no terrain
        obstruction, < 5 m of canopy) to the UAV hover point."""
        sys.path.insert(0, str(HERE.parents[1] / "scripts"))
        import channel3gpp as c3
        from world_geom import WorldGeom
        g = WorldGeom(self.world)
        hover = (0.0, 0.0, g.ground(0, 0) + hover_agl)
        x0 = -self.size / 2 + 15
        for x in np.arange(x0, -20.0, 2.0):           # may enter the clearing (forest)
            y = self.access_y
            if any(math.hypot(x - a, y - b) < c + 3 for a, b, c in self.taken):
                continue
            ant = (float(x), y, g.ground(x, y) + mast)
            L = g.link(hover, ant)
            diff = c3.bullington(L["profile"], hover[2], ant[2], 5.8) if L["profile"] else 0.0
            if not L["blockers"] and diff == 0.0 and L["canopy_m"] < 5.0:
                return {"x": round(float(x), 1), "y": round(y, 1), "ground_z": round(g.ground(x, y), 2),
                        "dist_to_home_m": round(math.hypot(x, y), 1), "walked_in_m": round(x - x0, 1),
                        "rule": "portable kit: walk in from the west edge, first free spot with a clear "
                                "line to the hover point (40 m above home)"}
        raise SystemExit(f"{self.world}: no clear ground-station spot on the walk-in line")

    def write(self, ground_rgba="0.30 0.45 0.22 1"):
        n_tiles = self.tree_tiles() if self.trees else 0
        if self.terrain is None:
            # Flat worlds get a flat ground grid + site.json too, so the ground
            # units are KINEMATIC everywhere (legged robots / rescuers on foot,
            # scripts/kinematic_ground.py): one robot type for every terrain,
            # and the only kind that can enter collapsed buildings (row 4).
            half = self.size / 2.0
            n = int(self.size / 5.0) + 1
            np.save(self.dir / "ground_grid.npy", np.zeros((n, n), np.float32))
            (self.dir / "site.json").write_text(json.dumps(
                {"name": self.name, "world": self.world, "size_m": float(self.size), "grid_m": 5.0,
                 "ground_motion": "kinematic", "ground_grid": "ground_grid.npy"}, indent=1) + "\n")
        if self.terrain is None:
            self.sdf.insert(1, FLAT_GROUND.format(s=int(self.size * 2), c=ground_rgba))
        self.sdf.append("  </world>\n</sdf>\n")
        (self.dir / f"{self.world}.sdf").write_text("".join(self.sdf))
        meta = {"world": self.world, "scenario": self.scenario, "size_m": self.size,
                "buildings": self.buildings, "trees": self.trees, "victims": self.victims,
                "props": self.props, "terrain": self.terrain,
                "robot_spawns": ROBOT_SPAWNS, "clear_radius_m": CLEAR_R,
                "generator": "worlds/g3/make_world.py"}
        (self.dir / "world_meta.json").write_text(json.dumps(meta, indent=1) + "\n")
        meta["ground_station"] = self.place_ground_station()
        (self.dir / "world_meta.json").write_text(json.dumps(meta, indent=1) + "\n")
        print(f"{self.world}: {len(self.buildings)} buildings, {len(self.trees)} trees, "
              f"{len(self.victims)} victims, {len(self.props)} props, {n_tiles} tree tiles -> {self.dir}")


# ── the four worlds ──────────────────────────────────────────────────────────
def rural():
    w = World("rural", "RMa", 700, seed=101)
    for cx, cy in [(-120, 160), (190, 60), (60, -210), (-230, -90)]:          # farmsteads
        b = w.building(w.rng.choice(["House 1", "House 2", "House 3"]), cx, cy, w.rng.uniform(0, 6.28))
        for _ in range(6):                                                      # yard trees
            for _try in range(30):
                x, y = cx + w.rng.uniform(-35, 35), cy + w.rng.uniform(-35, 35)
                if w.free(x, y, 4):
                    w.tree("oak", w.rng.choice([12, 14, 16]), x, y); break
        if w.free(cx + 18, cy - 14, 4):
            w.prop(w.rng.choice(["Pickup", "SUV"]), cx + 18, cy - 14, w.rng.uniform(0, 6.28), 4)
    for _ in range(3):                                                          # oak stands
        sx, sy = w.rng.uniform(-300, 300), w.rng.uniform(-300, 300)
        for _k in range(14):
            x, y = sx + w.rng.gauss(0, 18), sy + w.rng.gauss(0, 18)
            if w.free(x, y, 4):
                w.tree("oak", w.rng.choice([12, 14, 16]), x, y)
    for x in range(-330, 331, 55):                                               # pole line + farm road
        if w.free(x, -70, 2):
            w.prop("Telephone pole", x, -70, 0.0, 1.5)
    w.write("0.42 0.52 0.25 1")


def urban():
    w = World("urban", "urban", 600, seed=202)
    block, street = 46.0, 18.0
    pitch = block + street
    w.access_y = pitch / 2                     # along the street north of the plaza row
    intact = ["Apartment", "Office Building", "School", "Fire Station", "Police station", "House 1",
              "House 2", "House 3", "Law office", "Post office", "Gas Station", "Apartment", "Office Building"]
    damaged = {(1, 1): "Collapsed House", (-2, 1): "Collapsed Fire Station", (2, -2): "Collapsed police station",
               (-1, -3): "Collapsed industrial building", (3, 2): "Collapsed House"}
    for i in range(-4, 5):
        for j in range(-4, 5):
            cx, cy = i * pitch, j * pitch
            if abs(i) <= 0 and abs(j) <= 0:
                continue                                                       # the plaza (home)
            if max(abs(cx), abs(cy)) > w.size / 2 - pitch / 2:
                continue
            model = damaged.get((i, j))
            state = "collapsed" if model else "intact"
            model = model or w.rng.choice(intact)
            yaw = w.rng.choice([0, math.pi / 2, math.pi, 3 * math.pi / 2])
            try:
                b = w.building(model, cx, cy, yaw, state)
            except Exception as e:                                             # noqa: BLE001
                print(f"  skip {model}: {e}"); continue
            if state == "collapsed":
                w.victim(b, sitting=w.rng.random() < 0.5)
    for i in range(-4, 5):                                                     # street furniture
        for j in range(-4, 5):
            x, y = i * pitch + pitch / 2, j * pitch
            if w.free(x, y, 1.5) and w.rng.random() < 0.5:
                w.prop("Lamp Post", x, y, 0.0, 1.0)
            x, y = i * pitch, j * pitch + pitch / 2
            if w.free(x, y, 3) and w.rng.random() < 0.25:
                w.prop(w.rng.choice(["Hatchback", "Hatchback red", "SUV", "Pickup"]), x, y,
                       w.rng.choice([0, math.pi]), 3)
    for x, y, m in [(-58, 34, "Fire truck"), (48, -50, "Ambulance"), (-32, -60, "Jersey Barrier"),
                    (60, 52, "Dumpster"), (40, 40, "Construction Barrel"), (-50, -40, "Urban Wall Debris")]:
        if w.free(x, y, 2):
            w.prop(m, x, y, 0.0, 3)
    w.write("0.36 0.36 0.35 1")


def hilly():
    w = World("hilly", "RMa", 800, seed=303)
    n, step = 161, 5.0
    xs = np.linspace(-400, 400, n)
    X, Y = np.meshgrid(xs, xs)
    rng = np.random.default_rng(303)
    H = np.zeros_like(X)
    for _ in range(14):                                                        # ridges + hills
        cx, cy = rng.uniform(-420, 420, 2)
        if math.hypot(cx, cy) < 150:
            continue
        a, sx, sy, th = rng.uniform(25, 85), rng.uniform(40, 120), rng.uniform(25, 70), rng.uniform(0, np.pi)
        u = (X - cx) * np.cos(th) + (Y - cy) * np.sin(th)
        v = -(X - cx) * np.sin(th) + (Y - cy) * np.cos(th)
        H += a * np.exp(-(u / sx) ** 2 - (v / sy) ** 2)
    H += 6 * np.sin(X / 37.0) * np.cos(Y / 53.0)                                # small relief
    H *= 1 - np.exp(-(X ** 2 + Y ** 2) / (2 * 55.0 ** 2))                       # flat-ish valley at home
    np.save(w.dir / "ground_grid.npy", H.astype(np.float32))
    (w.dir / "site.json").write_text(json.dumps({"name": "hilly", "world": w.world, "size_m": 800.0,
                                                 "grid_m": step, "ground_motion": "kinematic",
                                                 "ground_grid": "ground_grid.npy"}, indent=1) + "\n")
    w.terrain = {"grid": "ground_grid.npy", "size_m": 800.0, "grid_m": step}
    w.ground = lambda x, y: float(_bilinear(H, x, y, 400.0, step))
    verts = np.column_stack([X.ravel(), Y.ravel(), H.ravel()])
    faces = []
    for j in range(n - 1):
        for i in range(n - 1):
            a = j * n + i
            faces += [(a, a + 1, a + n + 1), (a, a + n + 1, a + n)]
    tm = trimesh.Trimesh(verts, np.array(faces), process=False)
    # Normals are required: dartsim drops a collision submesh without them
    # (the terrain then had no collision). No vertex colours: gz ignores them.
    (w.dir / "terrain.obj").write_text(trimesh.exchange.obj.export_obj(
        tm, include_normals=True, include_color=False, include_texture=False))
    uri = RUNTIME_ROOT / "worlds/g3/hilly/terrain.obj"
    w.sdf.insert(1, f"""    <model name="terrain"><static>true</static><link name="link">
      <collision name="c"><geometry><mesh><uri>{uri}</uri></mesh></geometry>
        <surface><friction><ode><mu>0.9</mu><mu2>0.9</mu2></ode></friction></surface></collision>
      <visual name="v"><geometry><mesh><uri>{uri}</uri></mesh></geometry>
        <material><ambient>0.40 0.45 0.30 1</ambient><diffuse>0.45 0.50 0.32 1</diffuse></material></visual>
    </link></model>
""")
    for _ in range(420):                                                       # pines on the slopes
        x, y = w.rng.uniform(-380, 380), w.rng.uniform(-380, 380)
        if w.free(x, y, 3) and w.ground(x, y) > 12:
            w.tree("pine", w.rng.choice([14, 17, 20]), x, y)
    for _ in range(40):
        x, y = w.rng.uniform(-370, 370), w.rng.uniform(-370, 370)
        if w.free(x, y, 3):
            # not "Medium Rock Fall": it nests unversioned Fuel includes (no offline resolve)
            w.prop(w.rng.choice(["Falling Rock 1", "Falling Rock 3"]), x, y,
                   w.rng.uniform(0, 6.28), 3)
    w.write()


def forest():
    w = World("forest", "RMa", 500, seed=404)
    # 4553 trunk collisions ran gz at a real-time factor of 0.08 (14 Nov).
    # Wheeled robots cannot cross dense forest anyway: the ground units here
    # are rescuers on foot / legged robots (kinematic, scripts/
    # kinematic_ground.py), so trunks need no physics collision.
    w.tree_collisions = False
    np.save(w.dir / "ground_grid.npy", np.zeros((101, 101), np.float32))
    (w.dir / "site.json").write_text(json.dumps({"name": "forest", "world": w.world, "size_m": 500.0,
                                                 "grid_m": 5.0, "ground_motion": "kinematic",
                                                 "ground_grid": "ground_grid.npy"}, indent=1) + "\n")
    for _ in range(9000):
        x, y = w.rng.uniform(-240, 240), w.rng.uniform(-240, 240)
        if math.hypot(x, y) < 28 or not w.free(x, y, 3.2):
            continue
        if w.rng.random() < 0.55:
            w.tree("pine", w.rng.choice([16, 19, 22]), x, y)
        else:
            w.tree("oak", w.rng.choice([13, 15, 17]), x, y)
    w.write("0.26 0.33 0.18 1")


_PARTS = {}


def _tree_parts(kind):
    """Raw DAE sub-meshes of a Fuel tree as {part: (V, UV, N, F)} and the raw
    height; part = 'bark' for the piece that starts at the ground, else
    'branch' (crown cards)."""
    if kind in _PARTS:
        return _PARTS[kind]
    src = {"oak": "Oak tree", "pine": "Pine Tree"}[kind]
    dae = next((model_dir(src) / "meshes").glob("*.dae"))
    scene = trimesh.load(dae, process=False)
    acc, top = {}, 0.0
    for gname, g in scene.geometry.items():
        part = "bark" if g.bounds[0][2] < 1.0 else "branch"
        V = np.asarray(g.vertices, float)
        UV = np.asarray(g.visual.uv, float) if getattr(g.visual, "uv", None) is not None else np.zeros((len(V), 2))
        N = np.asarray(g.vertex_normals, float)
        F = np.asarray(g.faces, int)
        a = acc.setdefault(part, [[], [], [], [], 0])
        a[0].append(V); a[1].append(UV); a[2].append(N); a[3].append(F + a[4]); a[4] += len(V)
        top = max(top, g.bounds[1][2])
    _PARTS[kind] = ({p: (np.vstack(a[0]), np.vstack(a[1]), np.vstack(a[2]), np.vstack(a[3]))
                     for p, a in acc.items()}, top)
    return _PARTS[kind]


def _tree_material(kind, part):
    """The Fuel tree's own <material> for that part (Branch / Bark)."""
    import re
    src = {"oak": "Oak tree", "pine": "Pine Tree"}[kind]
    txt = (model_dir(src) / "model.sdf").read_text()
    name = "branch" if part == "branch" else "bark"
    vis = re.search(rf"<visual name=\"{name}\">.*?</visual>", txt, re.S).group(0)
    return re.search(r"<material>.*?</material>", vis, re.S).group(0)


def _write_obj(path, V, UV, N, F):
    with open(path, "w") as f:
        f.write("# baked tree tile (worlds/g3/make_world.py)\n")
        f.write("".join(f"v {a:.3f} {b:.3f} {c:.3f}\n" for a, b, c in V))
        f.write("".join(f"vt {u:.5f} {v:.5f}\n" for u, v in UV))
        f.write("".join(f"vn {a:.4f} {b:.4f} {c:.4f}\n" for a, b, c in N))
        f.write("".join(f"f {a+1}/{a+1}/{a+1} {b+1}/{b+1}/{b+1} {c+1}/{c+1}/{c+1}\n" for a, b, c in F))


def _bilinear(H, x, y, half, step):
    n = H.shape[0]
    fx = min(max((x + half) / step, 0.0), n - 1.001)
    fy = min(max((y + half) / step, 0.0), n - 1.001)
    i, j = int(fx), int(fy)
    ux, uy = fx - i, fy - j
    return ((1 - ux) * (1 - uy) * H[j, i] + ux * (1 - uy) * H[j, i + 1]
            + (1 - ux) * uy * H[j + 1, i] + ux * uy * H[j + 1, i + 1])


def _terrain_colours(H):
    """Valley grass -> slope scrub -> rocky tops, by height."""
    t = np.clip(H.ravel() / max(H.max(), 1.0), 0, 1)[:, None]
    grass, scrub, rock = np.array([88, 120, 60]), np.array([120, 118, 74]), np.array([140, 132, 120])
    c = np.where(t < 0.5, grass + (scrub - grass) * (t / 0.5), scrub + (rock - scrub) * ((t - 0.5) / 0.5))
    return np.column_stack([c, np.full(len(c), 255)]).astype(np.uint8)


CREDITS = """# Credits: 3GPP worlds (worlds/g3)

Models from Gazebo Fuel (https://app.gazebosim.org/fuel), owner OpenRobotics.
- CC BY 4.0 (attribution required): Rescue Randy, tent, Falling Rock 1, Falling Rock 3,
  Medium Rock Fall, and the building models; check each model's page for its exact licence.
- CC0: Oak tree, Pine Tree, Rescue Randy Sitting, Standing person, Walking person,
  Ambulance.

Fetched with `gz fuel download`. The worlds reference them by Fuel URL; nothing is
redistributed in this repo except scaled wrapper SDFs (models/sar_tree_*) that point to the
Fuel meshes.
"""

if __name__ == "__main__":
    builders = {"rural": rural, "urban": urban, "hilly": hilly, "forest": forest}
    for name in sys.argv[1:] or list(builders):
        builders[name]()
    (HERE / "CREDITS.md").write_text(CREDITS)
    from fuel_mesh import make_aliases
    print("model:// aliases for Fuel textures:", ", ".join(make_aliases()))
