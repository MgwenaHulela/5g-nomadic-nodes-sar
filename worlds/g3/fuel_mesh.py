"""Collision geometry of a cached Fuel model, in metres, in the model frame.

Reads the newest cached version under ~/.gz/fuel/fuel.gazebosim.org/
openrobotics/models/<name>/<ver>/, every <collision> of every link: <mesh>
(COLLADA/OBJ, with the file's <unit meter> and the SDF <scale>) and <box>.
Link and collision <pose> are applied (x y z roll pitch yaw).

Download first:  gz fuel download -u "https://fuel.gazebosim.org/1.0/OpenRobotics/models/<Name>"
"""
import re
import urllib.parse
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import trimesh

CACHE = Path.home() / ".gz/fuel/fuel.gazebosim.org/openrobotics/models"
FUEL_URL = "https://fuel.gazebosim.org/1.0/OpenRobotics/models/"


def model_dir(name):
    d = CACHE / urllib.parse.quote(name.lower())
    vers = sorted((p for p in d.iterdir() if p.name.isdigit()), key=lambda p: int(p.name))
    if not vers:
        raise FileNotFoundError(f"Fuel model '{name}' not cached: gz fuel download -u '{FUEL_URL}{name}'")
    return vers[-1]


def _pose(text):
    v = [float(x) for x in (text or "0 0 0 0 0 0").split()] + [0.0] * 6
    return trimesh.transformations.compose_matrix(angles=v[3:6], translate=v[0:3])


def _local(uri, mdir):
    if uri.startswith("http"):
        m = re.search(r"/models/[^/]+/\d+/files/(.+)$", uri)
        return mdir / urllib.parse.unquote(m.group(1))
    if uri.startswith("model://"):
        return mdir / uri.split("/", 3)[3]
    return mdir / uri


def _unit(path):
    if path.suffix.lower() != ".dae":
        return 1.0
    m = re.search(r'<unit[^>]*meter="([0-9.eE+-]+)"', path.read_text(errors="ignore")[:20000])
    return float(m.group(1)) if m else 1.0


def collision_mesh(name):
    """One trimesh of all collision geometry (model frame, metres)."""
    mdir = model_dir(name)
    root = ET.parse(mdir / "model.sdf").getroot()
    parts = []
    for link in root.iter("link"):
        T_link = _pose(link.findtext("pose"))
        for col in link.findall("collision"):
            T = T_link @ _pose(col.findtext("pose"))
            g = col.find("geometry")
            if g.find("mesh") is not None:
                me = g.find("mesh")
                path = _local(me.findtext("uri").strip(), mdir)
                m = trimesh.load(path, force="mesh", process=False)
                m.apply_scale(_unit(path))
                sc = [float(x) for x in (me.findtext("scale") or "1 1 1").split()]
                m.apply_transform(np.diag(sc + [1.0]))
            elif g.find("box") is not None:
                m = trimesh.creation.box([float(x) for x in g.find("box").findtext("size").split()])
            elif g.find("cylinder") is not None:
                cy = g.find("cylinder")
                m = trimesh.creation.cylinder(float(cy.findtext("radius")), float(cy.findtext("length")))
            else:
                continue
            m.apply_transform(T)
            parts.append(m)
    if not parts:
        raise ValueError(f"{name}: no collision geometry")
    return trimesh.util.concatenate(parts)


if __name__ == "__main__":
    import sys
    import logging
    logging.disable(logging.WARNING)
    for n in sys.argv[1:]:
        m = collision_mesh(n)
        lo, hi = m.bounds
        print(f"{n:30s} {len(m.faces):7d} faces  x {lo[0]:7.1f}..{hi[0]:6.1f}  y {lo[1]:7.1f}..{hi[1]:6.1f}  z {lo[2]:6.1f}..{hi[2]:6.1f} m")


ALIAS_DIR = Path(__file__).resolve().parents[2] / "models_fuel"


def make_aliases():
    """Fuel models refer to their own textures as model://house_1/..., a name
    that does not exist in the versioned cache (".../house%201/3/"): they then
    render black. Make models_fuel/<name> -> newest cached version for every
    such name referenced, and put models_fuel on GZ_SIM_RESOURCE_PATH."""
    ALIAS_DIR.mkdir(exist_ok=True)
    names = set()
    for f in CACHE.glob("*/*/**/*"):
        if f.suffix in (".sdf", ".material", ".dae", ".mtl", ".config"):
            names |= set(re.findall(r"model://([A-Za-z0-9_]+)", f.read_text(errors="ignore")))
    made = []
    for n in sorted(names):
        d = CACHE / urllib.parse.quote(n.replace("_", " ").lower())
        if not d.exists():
            continue
        target = sorted((p for p in d.iterdir() if p.name.isdigit()), key=lambda p: int(p.name))[-1]
        link = ALIAS_DIR / n
        if link.is_symlink() or link.exists():
            link.unlink()
        link.symlink_to(target)
        made.append(n)
    return made
