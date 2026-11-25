#!/usr/bin/env python3
"""Terrain-following ground units for mountain sites (site.json
ground_motion = "kinematic": Platteklip, Drakensberg).

Wheeled robots cannot work on 27-45 degree scree and cliffs (they slid
140 m down Platteklip in minutes, 14 Nov). There the ground units stand for
rescuers on foot or legged robots carrying the radio. The launcher spawns
them as STATIC models (physics cannot move them) and this mover drives them:
it listens to the same /model/<m>/cmd_vel the patrol already publishes and,
at 20 Hz, moves each unit along the ground surface:

  speed  = commanded speed x Tobler's hiking function relative to flat
           ground: exp(-3.5 |tan(slope) + 0.05|) / exp(-3.5 x 0.05)
           (Tobler 1993 [VERIFY citation]) — about walking pace on the flat,
           much slower uphill, a little faster on a gentle descent
  blocked where the slope ahead exceeds MAX_SLOPE_DEG (cliff faces)
  z      = ground + Z_OFFSET (scripts/site_ground.py)
An external teleport (the patrol's start positions) is adopted: a pose that
jumps more than RESYNC_M from the mover's own is taken as the new truth.

    python3 scripts/kinematic_ground.py --world sar_site_platteklip --robots alpha,bravo,charlie,delta
"""
import argparse
import math
import os
import sys
import threading
import time

sys.path.insert(0, "/usr/lib/python3/dist-packages")
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from gz.transport13 import Node                       # noqa: E402
from gz.msgs10.pose_pb2 import Pose                   # noqa: E402
from gz.msgs10.pose_v_pb2 import Pose_V               # noqa: E402
from gz.msgs10.twist_pb2 import Twist                 # noqa: E402
from gz.msgs10.boolean_pb2 import Boolean             # noqa: E402
from site_ground import Ground                        # noqa: E402

RATE_HZ = 20.0
Z_OFFSET = 0.05
MAX_SLOPE_DEG = 45.0
RESYNC_M = 2.0
TOBLER_FLAT = math.exp(-3.5 * 0.05)


def _setter(world, q):
    """Child process: performs the set_pose calls. It has NO subscriptions —
    in a process that also receives live topic traffic, the python binding's
    blocking request() timed out on every call (14 Nov), most likely because
    reply delivery and subscription callbacks contend for the interpreter."""
    sys.path.insert(0, "/usr/lib/python3/dist-packages")
    from gz.transport13 import Node
    from gz.msgs10.pose_pb2 import Pose
    from gz.msgs10.boolean_pb2 import Boolean
    node = Node()
    time.sleep(1.5)                        # service discovery
    parent = os.getppid()
    while True:
        # Exit with the parent (16 Nov): pkill on kinematic_ground.py killed only
        # the parent; this spawn child (no script name in its cmdline) lived on,
        # ~38 MB per bring-up, until 260 of them ran the PC out of memory.
        if os.getppid() != parent:
            return
        try:
            item = q.get(timeout=2.0)
        except Exception:                  # queue.Empty
            continue
        while not q.empty():               # only the newest batch matters
            item = q.get_nowait()
        for name, x, y, z, qz, qw in item:
            req = Pose(); req.name = name
            req.position.x, req.position.y, req.position.z = x, y, z
            req.orientation.z, req.orientation.w = qz, qw
            try:
                node.request(f"/world/{world}/set_pose", req, Pose, Boolean, 300)
            except Exception:
                pass


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--world", required=True)
    ap.add_argument("--robots", default="alpha,bravo,charlie,delta")
    a = ap.parse_args()
    ground = Ground(a.world)
    models = [f"sar_ground_{r}" for r in a.robots.split(",")]
    node = Node()
    # Requests on a node that also subscribes to the high-rate pose/info
    # stream time out (measured 14 Nov: 1000 ms timeouts vs 0 ms on a
    # separate node), so set_pose_vector goes through its own node.
    import multiprocessing as mp
    ctx = mp.get_context("spawn")
    setq = ctx.Queue()
    ctx.Process(target=_setter, args=(a.world, setq), daemon=True).start()
    lock = threading.Lock()
    state = {}          # model -> [x, y, yaw]
    seen = {}           # model -> latest (x, y, yaw) from Gazebo
    cmd = {m: (0.0, 0.0) for m in models}

    last_cb = [0.0]

    def pose_cb(msg):
        # pose/info arrives at ~physics rate; parsing every message held the
        # GIL so long that service replies starved (1 tick/s). 20 Hz is plenty.
        now = time.time()
        if now - last_cb[0] < 0.05:
            return
        last_cb[0] = now
        with lock:
            for p in msg.pose:
                if p.name in cmd:
                    q = p.orientation
                    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
                    seen[p.name] = (p.position.x, p.position.y, yaw)

    node.subscribe(Pose_V, f"/world/{a.world}/pose/info", pose_cb)
    for m in models:
        node.subscribe(Twist, f"/model/{m}/cmd_vel",
                       lambda msg, m=m: cmd.__setitem__(m, (msg.linear.x, msg.angular.z)))

    def slope_ahead(x, y, yaw, d=1.0):
        dz = ground(x + d * math.cos(yaw), y + d * math.sin(yaw)) - ground(x, y)
        return dz / d                                  # tan(slope), + uphill

    print(f"[kin] terrain-following units {models} on {a.world} "
          f"(Tobler speed, blocked over {MAX_SLOPE_DEG:.0f} deg)", flush=True)
    period = 1.0 / RATE_HZ
    last = time.time()
    ticks, t_stat, moved, fails, consecutive = 0, time.time(), {m: 0.0 for m in models}, 0, 0
    # Service discovery: a request sent right after creating the node times
    # out (the first versions did that every tick and never moved anything).
    time.sleep(1.5)
    last = time.time()
    while True:
        t0 = time.time()
        # Integrate over the REAL elapsed time: a slow tick must not slow the
        # units down (first version stepped 1/RATE_HZ per tick while blocking
        # set_pose calls stretched ticks to ~1 s: 16x too slow).
        dt, last = t0 - last, t0
        batch = []
        with lock:
            snap = dict(seen)
        for m in models:
            if m not in snap:
                continue
            gx, gy, gyaw = snap[m]
            st = state.get(m)
            if st is None or math.hypot(gx - st[0], gy - st[1]) > RESYNC_M:
                st = state[m] = [gx, gy, gyaw]          # first sight or external teleport
            v, w = cmd[m]
            st[2] += w * dt
            if abs(v) > 1e-3:
                heading = st[2] if v >= 0 else st[2] + math.pi
                tan_s = slope_ahead(st[0], st[1], heading)
                if math.degrees(math.atan(abs(tan_s))) <= MAX_SLOPE_DEG:
                    f = math.exp(-3.5 * abs(tan_s + 0.05)) / TOBLER_FLAT
                    st[0] += v * f * dt * math.cos(st[2])
                    st[1] += v * f * dt * math.sin(st[2])
                    moved[m] += abs(v * f * dt)
            batch.append((m, st[0], st[1], ground(st[0], st[1]) + Z_OFFSET,
                          math.sin(st[2] / 2), math.cos(st[2] / 2)))
        if batch:
            setq.put(batch)                       # the setter process applies it
        ticks += 1
        if time.time() - t_stat >= 5.0:
            print(f"[kin] {ticks / (time.time() - t_stat):.1f} ticks/s; cmd "
                  + " ".join(f"{m[11:]}={cmd[m][0]:.2f}" for m in models)
                  + "; moved " + " ".join(f"{m[11:]}={moved[m]:.1f}m" for m in models), flush=True)
            ticks, t_stat, fails = 0, time.time(), 0
        time.sleep(max(0.0, period - (time.time() - t0)))


if __name__ == "__main__":
    main()
