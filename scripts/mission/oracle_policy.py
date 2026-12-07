"""Oracle placement: an UPPER BOUND, not a deployable controller.

It knows what a fielded system cannot: the world geometry and the channel
model (scripts/g3_channel.py), so it may use path loss, LoS and terrain. It is
never used to train or feed the AI (scripts/ai/ is terrain-blind).

Every ORACLE_PERIOD_S it scores candidate UAV positions (over each robot, over
the team centroid, and on a grid around the team; ORACLE_AGLS above ground):
  1. midhaul: modelled SNR >= ORACLE_MH_MIN_DB, else the candidate is infeasible
  2. served robots: predicted UPLINK emulator loss <= ORACLE_SERVED_DB (the
     region where the emulated UE holds a link; docs/UE_RECOVERY_DIAGNOSIS)
  3. tie-break: lowest worst-robot uplink loss, then least movement
Shadowing is the one random term and is left out (the oracle knows the map,
not the realisation). It moves only for a real improvement (hysteresis).
"""
import math
import os
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))

PERIOD_S = float(os.environ.get("ORACLE_PERIOD_S", "10"))
AGLS = [float(v) for v in os.environ.get("ORACLE_AGLS", "40,70,100").split(",")]
GRID_M = float(os.environ.get("ORACLE_GRID_M", "30"))
SERVED_DB = float(os.environ.get("ORACLE_SERVED_DB", "20"))
MH_MIN_DB = float(os.environ.get("ORACLE_MH_MIN_DB", "18"))     # gamma_min, same as the AI and exploration (16 Nov)
PL_CAL_DB = float(os.environ.get("SAR_PL_CAL_DB", "96"))          # as channel_bridge.py
UL_OFFSET_DB = float(os.environ.get("SAR_UL_OFFSET_DB", "5"))


class Oracle:
    def __init__(self, world, ground, gs_xyz, world_half_m):
        from g3_channel import G3Channel
        import midhaul as mh
        self.ch = G3Channel(world, seed=0)
        self.mh = mh
        self.ground = ground
        self.gs = gs_xyz
        self.lim = world_half_m - 30.0
        self.target = None
        self.score = None
        self.next_t = 0.0
        self.last_eval_s = 0.0
        self.n_cand = 0

    def ul_loss(self, uav, robot_xyz, name):
        pl, _los, _k, _d, parts = self.ch.link(name, uav, robot_xyz)
        pl -= parts["shadow_db"]                       # deterministic part only
        return min(45.0, max(0.0, pl - PL_CAL_DB + UL_OFFSET_DB))

    def midhaul_snr(self, uav):
        if self.gs is None:
            return 99.0
        d = math.dist(uav, self.gs)
        ex = self.ch.midhaul_excess_db(uav, self.gs, self.mh.F_MH_HZ / 1e9)
        return self.mh.link(d, -self.mh.fspl_db(d, self.mh.F_MH_HZ) - ex)["snr_db"]

    def candidates(self, robots):
        xs = [p[0] for p in robots.values()]
        ys = [p[1] for p in robots.values()]
        cx, cy = sum(xs) / len(xs), sum(ys) / len(ys)
        pts = {(round(x), round(y)) for x, y in zip(xs, ys)} | {(round(cx), round(cy))}
        x0, x1 = min(xs) - GRID_M, max(xs) + GRID_M
        y0, y1 = min(ys) - GRID_M, max(ys) + GRID_M
        x = x0
        while x <= x1:
            y = y0
            while y <= y1:
                pts.add((round(x), round(y)))
                y += GRID_M
            x += GRID_M
        out = []
        for x, y in pts:
            x, y = max(-self.lim, min(self.lim, x)), max(-self.lim, min(self.lim, y))
            g = self.ground(x, y)
            out += [(float(x), float(y), g + a) for a in AGLS]
        return out

    def evaluate(self, uav, robots):
        t0 = time.time()
        best = None
        cands = self.candidates(robots) + ([tuple(uav)] if uav else [])   # staying put is a candidate
        for c in cands:
            if self.midhaul_snr(c) < MH_MIN_DB:
                continue
            ul = [self.ul_loss(c, p, r) for r, p in robots.items()]
            served = sum(v <= SERVED_DB for v in ul)
            move = math.dist(c, uav) if uav else 0.0
            key = (served, -max(ul), -move)
            if best is None or key > best[0]:
                best = (key, c)
        self.n_cand = len(cands)
        self.last_eval_s = time.time() - t0
        return best

    def choose(self, uav, robots):
        """robots: {name: (x, y, z)}; uav: (x, y, z) or None. Returns a target."""
        now = time.time()
        if now < self.next_t and self.target is not None:
            return self.target
        self.next_t = now + PERIOD_S
        best = self.evaluate(uav, robots)
        if best is None:                                  # no midhaul-feasible candidate
            return self.target or uav
        key, c = best
        if self.target is None:
            self.target, self.score = c, key
            return c
        # re-score the current target to compare like with like
        cur = self.target
        if self.midhaul_snr(cur) >= MH_MIN_DB:
            ul = [self.ul_loss(cur, p, r) for r, p in robots.items()]
            cur_key = (sum(v <= SERVED_DB for v in ul), -max(ul))
        else:
            cur_key = (-1, -99.0)
        if key[0] > cur_key[0] or (key[0] == cur_key[0] and key[1] > cur_key[1] + 3.0):
            self.target, self.score = c, key
        return self.target


def serve(world):
    """JSON-lines server, so the oracle runs in a clean interpreter: the mission
    runner puts the system dist-packages first (Gazebo bindings), and their old
    numpy breaks trimesh (16 Nov). Request: {"uav": [x,y,z]|null, "robots":
    {name: [x,y,z]}}; reply: {"target": [x,y,z], "score": ..., "n": .., "s": ..}."""
    import json
    from pathlib import Path
    # stdout is the JSON protocol; g3_channel prints a status line on construction
    # (UE antenna/rubble, added 25 Nov for E5), which the runner read as the reply
    # and crashed on (every j1 oracle run, found 29 Nov). Send all other prints to
    # stderr and write replies to the saved stdout only.
    proto, sys.stdout = sys.stdout, sys.stderr
    from g3_channel import G3Channel
    import midhaul as mh
    ground = G3Channel(world, seed=0).geom.ground
    meta = json.loads((Path(HERE).parents[1] / "worlds/g3" / world[7:] / "world_meta.json").read_text())
    o = Oracle(world, ground, mh.gs_position(world, ground), meta["size_m"] / 2)
    print(json.dumps({"ready": True}), file=proto, flush=True)
    for line in sys.stdin:
        try:
            req = json.loads(line)
            uav = tuple(req["uav"]) if req.get("uav") else None
            robots = {k: tuple(v) for k, v in req["robots"].items()}
            t = o.choose(uav, robots)
            out = {"target": list(t) if t else None, "score": list(o.score) if o.score else None,
                   "n": o.n_cand, "s": round(o.last_eval_s, 2)}
        except Exception as e:                                  # noqa: BLE001
            out = {"error": repr(e)}
        # numpy scalars (e.g. the served count when the channel returns numpy
        # floats) are not JSON-serialisable; the failed reply killed the runner's
        # UAV loop mid-mission in 16 fixed j1 runs (found 29 Nov 23:15)
        print(json.dumps(out, default=lambda o: o.item() if hasattr(o, "item") else str(o)),
              file=proto, flush=True)


if __name__ == "__main__":
    if len(sys.argv) >= 3 and sys.argv[1] == "serve":
        serve(sys.argv[2])
