#!/usr/bin/env python3
"""Build a real-terrain site (upgrade 5): Gazebo world + Sionna RT scene from
public elevation and OpenStreetMap data.

    python3 worlds/sites/make_site.py platteklip -33.9580 18.4130 --size 800

Writes worlds/sites/<name>/:
  terrain.obj, buildings.obj   meshes in a local ENU frame (x east, y north,
                               metres from the centre; z = metres above the
                               LOWEST ground in the square)
  <name>.sdf                   Gazebo world: terrain + buildings (static,
                               collision + visual), the stack's usual systems,
                               spherical_coordinates at the centre
  sionna/scene.xml + meshes    Mitsuba scene for Sionna RT, with ITU radio
                               materials (ground: medium dry ground, buildings:
                               concrete)
  site.json                    centre, size, elevation range, grid for
                               ground-height lookup (robots spawn ON the
                               terrain), sources and licences

Sources (both free, no key):
  elevation  AWS Terrain Tiles (Terrarium PNG, z15). In South Africa the
             underlying data is SRTM ~30 m; the z15 grid is finer than the
             data, so the terrain is smooth at ~30 m scale [VERIFY whether a
             finer national DEM is available for the paper].
  OSM        Overpass API: building footprints (height from `height` or
             `building:levels` x 3 m, else 6 m), woods/forest polygons
             (logged for the foliage model; not meshed as trees yet).
OpenStreetMap data is (c) OpenStreetMap contributors, ODbL.
"""
import argparse
import io
import json
import math
import os
import sys
import time
from pathlib import Path

import numpy as np
import requests
from PIL import Image

HERE = Path(__file__).resolve().parent
UA = {"User-Agent": "sar-sim-research/1.0"}
Z = 15
GRID_M = 5.0                       # terrain mesh resolution


# ── geometry helpers ─────────────────────────────────────────────────────────
def enu(lat, lon, lat0, lon0):
    x = (lon - lon0) * 111320.0 * math.cos(math.radians(lat0))
    y = (lat - lat0) * 110540.0
    return x, y


def tile_xy(lat, lon, z):
    n = 2 ** z
    x = (lon + 180.0) / 360.0 * n
    y = (1 - math.asinh(math.tan(math.radians(lat))) / math.pi) / 2 * n
    return x, y


def latlon_of_tile_px(tx, ty, px, py, z):
    n = 2 ** z
    lon = (tx + px / 256.0) / n * 360.0 - 180.0
    lat = math.degrees(math.atan(math.sinh(math.pi * (1 - 2 * (ty + py / 256.0) / n))))
    return lat, lon


# ── elevation ────────────────────────────────────────────────────────────────
def fetch_elevation(lat0, lon0, half):
    dlat = half / 110540.0
    dlon = half / (111320.0 * math.cos(math.radians(lat0)))
    x0, y0 = tile_xy(lat0 + dlat, lon0 - dlon, Z)
    x1, y1 = tile_xy(lat0 - dlat, lon0 + dlon, Z)
    tiles = {}
    for tx in range(int(x0), int(x1) + 1):
        for ty in range(int(y0), int(y1) + 1):
            url = f"https://s3.amazonaws.com/elevation-tiles-prod/terrarium/{Z}/{tx}/{ty}.png"
            r = requests.get(url, headers=UA, timeout=30)
            r.raise_for_status()
            a = np.asarray(Image.open(io.BytesIO(r.content)).convert("RGB"), dtype=np.float64)
            tiles[(tx, ty)] = a[..., 0] * 256 + a[..., 1] + a[..., 2] / 256 - 32768
    n = int(round(2 * half / GRID_M)) + 1
    xs = np.linspace(-half, half, n)
    ys = np.linspace(-half, half, n)
    H = np.zeros((n, n))
    for j, y in enumerate(ys):
        for i, x in enumerate(xs):
            lat = lat0 + y / 110540.0
            lon = lon0 + x / (111320.0 * math.cos(math.radians(lat0)))
            fx, fy = tile_xy(lat, lon, Z)
            tx, ty = int(fx), int(fy)
            px, py = (fx - tx) * 256, (fy - ty) * 256
            a = tiles[(tx, ty)]
            i0, j0 = min(int(px), 254), min(int(py), 254)
            ux, uy = px - i0, py - j0
            H[j, i] = ((1 - ux) * (1 - uy) * a[j0, i0] + ux * (1 - uy) * a[j0, i0 + 1]
                       + (1 - ux) * uy * a[j0 + 1, i0] + ux * uy * a[j0 + 1, i0 + 1])
    return xs, ys, H, len(tiles)


def terrain_mesh(xs, ys, H, z0):
    import trimesh
    n = len(xs)
    X, Y = np.meshgrid(xs, ys)
    verts = np.column_stack([X.ravel(), Y.ravel(), (H - z0).ravel()])
    faces = []
    for j in range(n - 1):
        for i in range(n - 1):
            a, b, c, d = j * n + i, j * n + i + 1, (j + 1) * n + i, (j + 1) * n + i + 1
            faces += [[a, b, d], [a, d, c]]
    return trimesh.Trimesh(vertices=verts, faces=np.asarray(faces), process=False)


# ── OpenStreetMap ────────────────────────────────────────────────────────────
def fetch_osm(lat0, lon0, half):
    dlat = half / 110540.0
    dlon = half / (111320.0 * math.cos(math.radians(lat0)))
    bbox = f"{lat0 - dlat},{lon0 - dlon},{lat0 + dlat},{lon0 + dlon}"
    q = (f'[out:json][timeout:90];(way["building"]({bbox});'
         f'way["landuse"="forest"]({bbox});way["natural"="wood"]({bbox}););out geom tags;')
    for attempt in range(4):
        r = requests.post("https://overpass-api.de/api/interpreter", data={"data": q},
                          headers=UA, timeout=120)
        if r.status_code == 200:
            return r.json()["elements"]
        time.sleep(5 * (attempt + 1))
    r.raise_for_status()


def building_height(tags):
    for k in ("height", "building:height"):
        try:
            return float(str(tags[k]).split()[0])
        except (KeyError, ValueError):
            pass
    try:
        return 3.0 * float(tags["building:levels"])
    except (KeyError, ValueError):
        return 6.0


def buildings_mesh(elements, lat0, lon0, half, ground_at):
    import trimesh
    from shapely.geometry import Polygon
    meshes, n = [], 0
    for e in elements:
        t = e.get("tags", {})
        if "building" not in t or "geometry" not in e:
            continue
        pts = [enu(p["lat"], p["lon"], lat0, lon0) for p in e["geometry"]]
        if len(pts) < 4:
            continue
        poly = Polygon(pts)
        if not poly.is_valid or poly.area < 4 or max(abs(c) for xy in pts for c in xy) > half:
            continue
        h = building_height(t)
        c = poly.centroid
        base = ground_at(c.x, c.y) - 0.5            # sink slightly into the slope
        m = trimesh.creation.extrude_polygon(poly, h + 0.5)
        m.apply_translation([0, 0, base])
        meshes.append(m)
        n += 1
    return (trimesh.util.concatenate(meshes) if meshes else None), n


# ── outputs ──────────────────────────────────────────────────────────────────
WORLD_TMPL = """<?xml version="1.0"?>
<!-- GENERATED by worlds/sites/make_site.py ({name}): real terrain + OSM
     buildings around ({lat0}, {lon0}), {size:.0f} m square. Elevation: AWS Terrain
     Tiles (SRTM ~30 m in SA). Buildings: (c) OpenStreetMap contributors, ODbL. -->
<sdf version="1.9">
  <world name="{world}">
    <physics name="1ms" type="ignore">
      <max_step_size>0.001</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>
    <plugin filename="gz-sim-air-pressure-system" name="gz::sim::systems::AirPressure"/>
    <plugin filename="gz-sim-magnetometer-system" name="gz::sim::systems::Magnetometer"/>
    <plugin filename="gz-sim-navsat-system" name="gz::sim::systems::NavSat"/>
    <spherical_coordinates>
      <surface_model>EARTH_WGS84</surface_model>
      <world_frame_orientation>ENU</world_frame_orientation>
      <latitude_deg>{lat0}</latitude_deg>
      <longitude_deg>{lon0}</longitude_deg>
      <elevation>{zmin:.1f}</elevation>
      <heading_deg>0</heading_deg>
    </spherical_coordinates>
    <light type="directional" name="sun">
      <cast_shadows>true</cast_shadows>
      <pose>0 0 400 0 0 0</pose>
      <diffuse>0.9 0.9 0.9 1</diffuse>
      <direction>-0.5 0.1 -0.9</direction>
    </light>
    <model name="terrain">
      <static>true</static>
      <link name="link">
        <collision name="c"><geometry><mesh><uri>{dir}/terrain.obj</uri></mesh></geometry></collision>
        <visual name="v"><geometry><mesh><uri>{dir}/terrain.obj</uri></mesh></geometry>
          <material><diffuse>0.45 0.42 0.32 1</diffuse></material></visual>
      </link>
    </model>
{buildings}
  </world>
</sdf>
"""

BUILD_TMPL = """    <model name="buildings">
      <static>true</static>
      <link name="link">
        <collision name="c"><geometry><mesh><uri>{dir}/buildings.obj</uri></mesh></geometry></collision>
        <visual name="v"><geometry><mesh><uri>{dir}/buildings.obj</uri></mesh></geometry>
          <material><diffuse>0.7 0.7 0.7 1</diffuse></material></visual>
      </link>
    </model>"""

SIONNA_XML = """<scene version="2.1.0">
  <!-- GENERATED by worlds/sites/make_site.py for Sionna RT -->
  <bsdf type="itu-radio-material" id="mat-ground"><string name="type" value="medium_dry_ground"/><float name="thickness" value="1.0"/></bsdf>
  <bsdf type="itu-radio-material" id="mat-concrete"><string name="type" value="concrete"/><float name="thickness" value="0.3"/></bsdf>
  <shape type="ply" id="terrain"><string name="filename" value="meshes/terrain.ply"/><ref id="mat-ground" name="bsdf"/></shape>
{buildings}</scene>
"""


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("name")
    ap.add_argument("lat", type=float)
    ap.add_argument("lon", type=float)
    ap.add_argument("--size", type=float, default=800.0)
    ap.add_argument("--ground-motion", choices=["wheeled", "kinematic"], default="wheeled",
                    help="kinematic for mountain sites: units follow the terrain "
                         "(scripts/kinematic_ground.py) instead of driving on physics")
    ap.add_argument("--canopy-m", type=float, default=0.0,
                    help="forest canopy height over the WHOLE square (0 = none); the "
                         "bridge adds Weissberger foliage loss through it (e.g. knysna 25)")
    a = ap.parse_args()
    out = HERE / a.name
    (out / "sionna/meshes").mkdir(parents=True, exist_ok=True)
    half = a.size / 2

    print(f"[site] {a.name}: elevation tiles...", flush=True)
    xs, ys, H, ntiles = fetch_elevation(a.lat, a.lon, half)
    zmin, zmax = float(H.min()), float(H.max())
    print(f"[site] elevation {zmin:.0f}-{zmax:.0f} m over {a.size:.0f} m ({ntiles} tiles)", flush=True)

    def ground_at(x, y):
        i = int(round((x + half) / GRID_M)); j = int(round((y + half) / GRID_M))
        i = min(max(i, 0), len(xs) - 1); j = min(max(j, 0), len(ys) - 1)
        return float(H[j, i] - zmin)

    terr = terrain_mesh(xs, ys, H, zmin)
    # Normals are required: without them Gazebo's physics (dartsim) ignores
    # the mesh ("normal count 0 ... will be ignored") and robots fall through.
    terr.fix_normals()
    terr.export(out / "terrain.obj", include_normals=True)
    terr.export(out / "sionna/meshes/terrain.ply")

    print("[site] OpenStreetMap...", flush=True)
    els = fetch_osm(a.lat, a.lon, half)
    bmesh, nb = buildings_mesh(els, a.lat, a.lon, half, ground_at)
    nforest = sum(1 for e in els if e.get("tags", {}).get("landuse") == "forest"
                  or e.get("tags", {}).get("natural") == "wood")
    if bmesh is not None:
        bmesh.export(out / "buildings.obj", include_normals=True)
        bmesh.export(out / "sionna/meshes/buildings.ply")
    world = f"sar_site_{a.name}"
    # Mesh URIs via the ~/sar_sim symlink: the real path has a space and an
    # apostrophe ("Innocent's Files"), which mesh URIs handle badly.
    link = Path.home() / "sar_sim" / "worlds" / "sites" / a.name
    uri_dir = str(link) if link.exists() else str(out)
    (out / f"{world}.sdf").write_text(WORLD_TMPL.format(
        name=a.name, lat0=a.lat, lon0=a.lon, size=a.size, world=world, zmin=zmin,
        dir=uri_dir, buildings=BUILD_TMPL.format(dir=uri_dir) if bmesh is not None else ""))
    (out / "sionna/scene.xml").write_text(SIONNA_XML.format(buildings=(
        '  <shape type="ply" id="buildings"><string name="filename" value="meshes/buildings.ply"/>'
        '<ref id="mat-concrete" name="bsdf"/></shape>\n') if bmesh is not None else ""))
    np.save(out / "ground_grid.npy", (H - zmin).astype(np.float32))
    meta = {"name": a.name, "world": world, "lat0": a.lat, "lon0": a.lon, "size_m": a.size,
            "grid_m": GRID_M, "elev_min_m": zmin, "elev_max_m": zmax,
            "centre_ground_z": ground_at(0, 0), "buildings": nb, "forest_polygons": nforest,
            "foliage_canopy_m": a.canopy_m,
            "ground_motion": a.ground_motion,
            "ground_grid": "ground_grid.npy (rows = y from -size/2, cols = x from -size/2)",
            "sources": {"elevation": "AWS Terrain Tiles terrarium z15 (SRTM ~30 m in SA)",
                        "osm": "Overpass API, (c) OpenStreetMap contributors, ODbL"},
            "created_utc": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime())}
    (out / "site.json").write_text(json.dumps(meta, indent=2) + "\n")
    print(f"[site] {nb} buildings, {nforest} forest polygons -> {out}", flush=True)


if __name__ == "__main__":
    main()
