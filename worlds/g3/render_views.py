#!/usr/bin/env python3
"""Paper figures of the 3GPP worlds: render each world from fixed cameras with
Gazebo's own renderer (ogre2, NVIDIA GPU, headless) at 1920x1080.

For each world it writes a render-only copy of the SDF with
  - the scenario: UAV (x500) at its 40 m hover over home, the 4 robots at their
    spawn points, the portable ground kit, the launch pad;
  - static cameras whose sensors save frames (gz-sensors <save>);
runs the server for a few seconds and keeps the last frame of each camera:
  paper/figs/worlds/<world>_<view>.png

    python3 worlds/g3/render_views.py rural urban hilly forest
Run inside a stack (needs gz + the NVIDIA EGL env), e.g.:
    scripts/stack_ns/stackctl.sh exec 2 'python3 worlds/g3/render_views.py urban'
"""
import json
import math
import os
import shutil
import subprocess
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[1]
RUN = Path.home() / "sar_sim"                      # space-free path for gz
OUT = REPO / "paper/figs/worlds"
W, H = 1920, 1080


def ground(world, x, y):
    sys.path.insert(0, str(REPO / "scripts"))
    from site_ground import Ground
    return Ground(world)(x, y)


def look(cam, tgt):
    dx, dy, dz = (tgt[i] - cam[i] for i in range(3))
    yaw = math.atan2(dy, dx)
    pitch = math.atan2(-dz, math.hypot(dx, dy))
    return f"{cam[0]:.2f} {cam[1]:.2f} {cam[2]:.2f} 0 {pitch:.4f} {yaw:.4f}"


def views(name, meta, g):
    h0 = g(0, 0)
    home = (0.0, 0.0, h0 + 15)
    v = {"overview": ((-175, -150, h0 + 115), (25, 15, h0)),
         "team": ((4, -9, g(4, -9) + 2.2), (17, 1, g(17, 1) + 0.3)),
         "uav": ((-9, -7, h0 + 43), (0, 0, h0 + 40))}
    if name == "urban":
        for k, b in enumerate([b for b in meta["buildings"] if b["state"] != "intact"][:2]):
            bx, by = b["x"], b["y"]
            r = math.hypot(bx, by) or 1.0
            ux, uy = bx / r, by / r
            v[f"collapsed{k + 1}"] = ((bx - ux * 30 - uy * 12, by - uy * 30 + ux * 12, 12), (bx, by, 2))
        v["street"] = ((-150, 32, 6), (0, 32, 8))
    if name == "hilly":
        v["ridges"] = ((-30, -30, h0 + 60), (250, 220, h0 + 40))
    if name == "forest":
        v["canopy"] = ((-40, -10, 6), (60, 40, 10))
    if name == "rural":
        b = meta["buildings"][0]
        r = math.hypot(b["x"], b["y"]) or 1.0
        v["farmstead"] = ((b["x"] * (1 - 75 / r), b["y"] * (1 - 75 / r), 28), (b["x"], b["y"], 4))
    gs = meta["ground_station"]
    v["groundkit"] = ((gs["x"] + 9, gs["y"] - 7, gs["ground_z"] + 3.5), (gs["x"], gs["y"], gs["ground_z"] + 1.5))
    return v


def camera(name, pose, out_dir):
    return f"""    <model name="cam_{name}"><static>true</static><pose>{pose}</pose><link name="l">
      <sensor name="cam_{name}" type="camera"><always_on>1</always_on><update_rate>2</update_rate>
        <camera><horizontal_fov>1.15</horizontal_fov>
          <image><width>{W}</width><height>{H}</height><format>R8G8B8</format></image>
          <clip><near>0.3</near><far>3000</far></clip>
          </camera><topic>/render/{name}</topic>
      </sensor></link></model>
"""


def scenario(meta, g, world):
    h0 = g(0, 0)
    s = [f"""    <include><uri>model://x500_base</uri><name>uav</name><pose>0 0 {h0 + 40:.2f} 0 0 0</pose><static>true</static></include>
"""]
    for i, (x, y) in enumerate(meta["robot_spawns"]):
        s.append(f"    <include><uri>model://sar_burger</uri><name>robot{i}</name>"
                 f"<pose>{x} {y} {g(x, y) + 0.05:.2f} 0 0 {i * 1.3:.2f}</pose><static>true</static></include>\n")
    gs = meta["ground_station"]
    yaw = math.atan2(-gs["y"], -gs["x"])
    s.append(f"    <include><uri>model://sar_ground_station</uri><name>kit</name>"
             f"<pose>{gs['x']} {gs['y']} {gs['ground_z']:.2f} 0 0 {yaw:.3f}</pose></include>\n")
    return "".join(s)


def render(name):
    world = f"sar_g3_{name}"
    meta = json.loads((HERE / name / "world_meta.json").read_text())
    g = lambda x, y: ground(world, x, y)                                    # noqa: E731
    tmp = Path("/tmp/sar_render") / name
    shutil.rmtree(tmp, ignore_errors=True)
    tmp.mkdir(parents=True)
    vs = views(name, meta, g)
    sdf = (HERE / name / f"{world}.sdf").read_text()
    add = scenario(meta, g, world) + "".join(camera(k, look(c, t), tmp) for k, (c, t) in vs.items())
    sdf = sdf.replace("  </world>", add + "  </world>")
    # OGRE 1, like the viewer (view_gui.sh): many Fuel models (the houses)
    # carry only OGRE-1 material scripts, which OGRE 2 renders black.
    sdf = sdf.replace("<render_engine>ogre2</render_engine>", "<render_engine>ogre</render_engine>")
    (tmp / "render.sdf").write_text(sdf)
    env = dict(os.environ, GZ_PARTITION=f"render_{name}",
               __NV_PRIME_RENDER_OFFLOAD="1", __GLX_VENDOR_LIBRARY_NAME="nvidia",
               __EGL_VENDOR_LIBRARY_FILENAMES="/usr/share/glvnd/egl_vendor.d/10_nvidia.json",
               GZ_SIM_RESOURCE_PATH=":".join([str(RUN / "models"), str(RUN / "models_fuel"),
                                              str(Path.home() / "Desktop/Msc-Research/simulation/PX4-gazebo-models/models"),
                                              # sar_burger builds on TurtleBot3 (same paths as start_full_stack.sh)
                                              str(Path.home() / "turtlebot3_ws/src/turtlebot3_simulations/turtlebot3_gazebo/models"),
                                              str(Path.home() / "turtlebot3_ws/src/turtlebot3/turtlebot3_description"),
                                              os.environ.get("GZ_SIM_RESOURCE_PATH", "")]))
    gzbin = shutil.which("gz")
    p = subprocess.Popen([gzbin, "sim", "-s", "-r", str(tmp / "render.sdf")],
                         env=env, stdout=open(tmp / "gz.log", "w"), stderr=subprocess.STDOUT)
    # Cameras render only while something subscribes to them: subscribe here
    # and keep the 4th frame of each (the first can be half-loaded).
    os.environ["GZ_PARTITION"] = env["GZ_PARTITION"]
    sys.path.insert(0, "/usr/lib/python3/dist-packages")
    from gz.transport13 import Node
    from gz.msgs10.image_pb2 import Image as ImgMsg
    import numpy as np
    from PIL import Image
    got, count = {}, {}

    def cb_for(k):
        def cb(msg):
            count[k] = count.get(k, 0) + 1
            if count[k] == 4:
                a = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, 3)
                got[k] = a.copy()
        return cb
    node = Node()
    for k in vs:
        node.subscribe(ImgMsg, f"/render/{k}", cb_for(k))
    t0 = time.time()
    while time.time() - t0 < 300 and len(got) < len(vs) and p.poll() is None:
        time.sleep(2)
    p.terminate()
    try:
        p.wait(10)
    except subprocess.TimeoutExpired:
        p.kill()
    OUT.mkdir(parents=True, exist_ok=True)
    for k in vs:
        if k in got:
            Image.fromarray(got[k]).save(OUT / f"{name}_{k}.png")
            print(f"  {name}_{k}.png")
        else:
            print(f"  {name}_{k}: NO FRAME ({count.get(k, 0)} msgs; see {tmp}/gz.log)")


if __name__ == "__main__":
    for n in sys.argv[1:] or ["rural", "hilly", "urban", "forest"]:
        print(f"== {n}")
        render(n)
