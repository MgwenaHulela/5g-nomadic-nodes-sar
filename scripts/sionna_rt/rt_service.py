#!/usr/bin/env python3
"""Sionna RT propagation service for a real-terrain site (upgrade 5).

The channel bridge (Gazebo python) cannot import Sionna (private packages,
NumPy 2), so it runs this as a child and speaks JSON lines:

  request : {"uav": [x, y, z], "rx": {"alpha": [x, y, z], ...}}   (site ENU, m)
  reply   : {"ok": true, "gain_db": {"alpha": -88.1, ...},
             "los": {"alpha": true, ...}, "paths": {...}, "ms": 140}

gain_db is the total ray-traced path gain (sum of path powers): direct ray,
specular reflections off terrain and buildings (up to MAX_DEPTH bounces) and
diffraction over edges and ridges, at the stack's carrier (3.31968 GHz) with
isotropic antennas. It is the LARGE-SCALE channel: the bridge keeps its own
fast fading (SAR_CHANNEL=flat) on top and drops its statistical path-loss,
excess-loss and shadowing models, which the geometry now replaces.

    PYTHONPATH=.sionna_pylib PYTHONNOUSERSITE=1 python3 scripts/sionna_rt/rt_service.py platteklip
"""
import json
import os
import sys
import time
from pathlib import Path

import numpy as np
import mitsuba as mi

mi.set_variant("cuda_ad_mono_polarized")
import sionna.rt as rt  # noqa: E402

FC_HZ = 3.31968e9
MAX_DEPTH = int(os.environ.get("SAR_RT_MAX_DEPTH", "3"))
# Rays launched per transmitter. After the first call (GPU JIT compile,
# ~1-2 s) Sionna's full 1e6 rays, depth 3, with diffraction took ~31 ms per
# 4-robot update on the RTX 5060 Ti (14 Nov), well inside the bridge's 0.5 s.
# 1e5 rays undersampled weak paths (-3 dB on one link, lost another).
SAMPLES = int(float(os.environ.get("SAR_RT_SAMPLES", "1e6")))
FLOOR_DB = -200.0          # reported when no path exists at all


def main():
    site = sys.argv[1]
    d = Path(__file__).resolve().parents[2] / "worlds/sites" / site
    out = sys.stdout
    sys.stdout = sys.stderr
    scene = rt.load_scene(str(d / "sionna/scene.xml"))
    scene.frequency = FC_HZ
    scene.tx_array = rt.PlanarArray(num_rows=1, num_cols=1, pattern="iso", polarization="V")
    scene.rx_array = scene.tx_array
    scene.add(rt.Transmitter("uav", position=mi.Point3f(0, 0, 100)))
    solver = rt.PathSolver()
    rx_names = []
    out.write(json.dumps({"ok": True, "ready": True, "site": site}) + "\n"); out.flush()
    for line in sys.stdin:
        try:
            req = json.loads(line)
            t = time.time()
            scene.get("uav").position = mi.Point3f(*req["uav"])
            names = sorted(req["rx"])
            if names != rx_names:
                for n in rx_names:
                    scene.remove(n)
                for n in names:
                    scene.add(rt.Receiver(n, position=mi.Point3f(*req["rx"][n])))
                rx_names = names
            else:
                for n in names:
                    scene.get(n).position = mi.Point3f(*req["rx"][n])
            paths = solver(scene, max_depth=MAX_DEPTH, samples_per_src=SAMPLES,
                           los=True, specular_reflection=True,
                           diffuse_reflection=False, refraction=False, diffraction=True,
                           synthetic_array=True)
            a, _ = paths.cir(out_type="numpy")
            types = np.asarray(paths.interactions.numpy()) if hasattr(paths, "interactions") else None
            rep = {"gain_db": {}, "paths": {}, "los": {}}
            for k, n in enumerate(names):
                p = np.abs(a[k]) ** 2
                g = float(p.sum())
                rep["gain_db"][n] = 10 * np.log10(g) if g > 0 else FLOOR_DB
                per_path = p.sum(axis=(0, 1, 2, 4))
                rep["paths"][n] = int(np.count_nonzero(per_path > 0))
                # LoS: a path with no interaction at all (depth-0)
                if types is not None and types.ndim >= 3:
                    first = types[0, k] if types.shape[1] > k else None
                    rep["los"][n] = bool(first is not None and np.any(
                        (np.asarray(first) == 0).all(axis=0) & (per_path > 0)))
            rep["ms"] = round((time.time() - t) * 1000)
            rep["ok"] = True
        except Exception as e:
            rep = {"ok": False, "error": repr(e)}
        out.write(json.dumps(rep) + "\n"); out.flush()


if __name__ == "__main__":
    main()
