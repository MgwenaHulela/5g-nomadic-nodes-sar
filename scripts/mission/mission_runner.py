#!/usr/bin/env python3
"""Mission runner for the new experiments (14 Nov 2026).

Runs ONE mission on a running stack (start_full_stack.sh, a 3GPP world
sar_g3_*), with one UAV placement policy, and logs every metric of
docs/NEW_EXPERIMENT_METRICS_AND_MODEL.md once per second.

Missions (robot duties):
  sweep    rural / hilly / forest: the team searches one half-disc region
           (direction from the seed); each robot a 45-degree slice of it, in
           outward arcs 50 m apart (lawnmower in polar form)
  streets  urban (row 3): robots patrol the street grid (random routes)
  damaged  urban (row 4): robots go along streets to the collapsed buildings,
           enter them to the casualty and stay to triage, then move on;
           SAR_RUBBLE_DB (stack env) sets the extra rubble loss

Policies (UAV placement; arms of the experiment):
  hover     B0: hold 40 m above home
  centroid  B1: fly over the centroid of the robots' GPS positions, 40 m AGL
  explore   data collection: visit varied positions and altitudes
  ai        the trained model (scripts/ai/, added later)

Everything random (sectors, routes, building order, exploration) comes from
--seed, so the same seed gives the same robot paths in every arm (paired).

Outputs (logs/):
  mission_<run_id>.csv      one row per second: UAV, per robot position,
                            C2 (100 Hz probe, rolling 10 s), telemetry AoI,
                            LiDAR/thermal delivery, video, DU MAC stats,
                            midhaul, duty-ready (default thresholds), events
  mission_<run_id>.json     the run's setup (world, mission, policy, seed, ...)
  plus the stream collectors' own CSVs, fastradio_<run_id>.csv and
  px4_telemetry_<run_id>.csv

    SAR_WORLD=sar_g3_urban python3 scripts/mission/mission_runner.py \\
        --mission damaged --policy hover --duration 1200 --seed 1 --run-id test1
"""
import argparse
import csv
import json
import math
import os
import random
import signal
import subprocess
import sys
import threading
import time
from datetime import datetime, timezone
from pathlib import Path

HERE = Path(__file__).resolve().parent
SCRIPTS = HERE.parent
REPO = SCRIPTS.parent
sys.path.insert(0, str(SCRIPTS))
sys.path.insert(0, str(HERE))
sys.path.insert(0, "/usr/lib/python3/dist-packages")

import auto_patrol as ap                 # noqa: E402  (stack helpers: watchdog, re-attach)
from c2_probe import C2Prober, PORT as C2_PORT   # noqa: E402
from mac_stats import MacStats, FIELDS as MAC_FIELDS   # noqa: E402
from site_ground import Ground           # noqa: E402

SPEED_MS = 1.5                 # legged robot / rescuer pace on the flat; Tobler-scaled on slopes
WP_TOL_M = 2.0
HOVER_AGL = 40.0
UAV_PERIOD_S = 5.0
WARMUP_S = 20.0                # streams settle; analysis drops the first rows
# Default duty-ready setting (design doc; C2 revised 14 Nov, user option 2):
# C2 = the COMMAND reaching the robot: one-way downlink delivery >= 99.9 %
# (rolling 10 s) and p95 one-way delay <= 50 ms (TR 36.777, nearest analogue).
# Round trip is still logged (c2_p95_ms) for reference.
DUTY = {"c2_dl_deliv": 99.9, "c2_dl_p95": 50.0, "aoi_ms": 1000.0, "sens_deliv": 95.0,
        "vid_mbps": 0.48, "vid_frames": 95.0}
SENSOR_COLS = ["timestamp", "robot", "stream", "sent", "delivered", "delivery_pct",
               "goodput_kbps", "latency_ms", "latency_p95_ms", "aoi_ms"]
RLF_CONFIRM_S = ap.RLF_CONFIRM_S
SEARCH_RESTART_S = 600.0       # searching this long while assist-eligible: the UE is stuck, relaunch


def sync_state():
    """The channel bridge's per-robot UE sync state (scripts/sync_assist.py);
    empty if the bridge is not publishing (old bridge, or stale > 5 s)."""
    try:
        with open("/tmp/sync_state.json") as f:
            st = json.load(f)
        return st if st and time.time() - max(v["t"] for v in st.values()) < 5.0 else {}
    except (OSError, ValueError, KeyError):
        return {}
RLF_MAX_FAILURES = ap.RLF_MAX_FAILURES


# ── missions ──────────────────────────────────────────────────────────────────
def street_lines(size):
    pitch = 64.0
    return [(k + 0.5) * pitch for k in range(-6, 6) if abs((k + 0.5) * pitch) <= size / 2 - 25]


def densify(pts, step=8.0):
    out = [pts[0]]
    for (x0, y0, d0), (x1, y1, d1) in zip(pts, pts[1:]):
        n = max(1, int(math.hypot(x1 - x0, y1 - y0) / step))
        for i in range(1, n + 1):
            out.append((x0 + (x1 - x0) * i / n, y0 + (y1 - y0) * i / n, d1 if i == n else 0.0))
    return out


def manhattan(a, b):
    """Street route from intersection a to b: along x, then along y."""
    return [(b[0], a[1], 0.0), (b[0], b[1], 0.0)]


def mission_sweep(meta, rng, robots):
    rmax = {"sar_g3_rural": 300, "sar_g3_hilly": 330, "sar_g3_forest": 210}.get(meta["world"], 250)
    # The team searches ONE region (a half-disc whose direction comes from the
    # seed, e.g. the casualty's last known position), each robot a 45-degree
    # slice of it. A full circle kept the team centroid at home (14 Nov smoke
    # test), so following the centroid degenerated into hovering.
    rot = rng.uniform(0, 2 * math.pi)
    plans = {}
    for i, r in enumerate(robots):
        a0 = rot + i * math.pi / 4
        sx, sy = meta["robot_spawns"][i]
        pts = [(sx, sy, 0.0)]
        # lanes 50 m apart: a thermal camera sees ~25 m each side of the path
        rad, k = 50.0 + rng.uniform(0, 10), 0
        while rad <= rmax:
            angs = [a0 + t * (math.pi / 4) / 8 for t in range(9)]
            if k % 2:
                angs.reverse()
            pts += [(rad * math.cos(a), rad * math.sin(a), 0.0) for a in angs]
            rad += 50.0
            k += 1
        # second pass inward on lanes offset by 25 m: covers the gaps between
        # the first pass's lanes and keeps the robot busy for the whole run
        rad -= 75.0
        while rad >= 40.0:
            angs = [a0 + t * (math.pi / 4) / 8 for t in range(9)]
            if k % 2:
                angs.reverse()
            pts += [(rad * math.cos(a), rad * math.sin(a), 0.0) for a in angs]
            rad -= 50.0
            k += 1
        # searches continue until recalled: re-sweep the slice (alternating
        # direction) until the plan outlasts a run at full flat-ground speed
        base, back = pts[1:], True
        while sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(pts, pts[1:])) < 2400.0:
            pts += base[::-1] if back else base
            back = not back
        plans[r] = densify(pts)
    return plans


def mission_streets(meta, rng, robots):
    lines = street_lines(meta["size_m"])
    plans = {}
    for i, r in enumerate(robots):
        sx, sy = meta["robot_spawns"][i]
        cur = (min(lines, key=lambda c: abs(c - sx)), min(lines, key=lambda c: abs(c - sy)))
        pts, prev = [(sx, sy, 0.0), (cur[0], cur[1], 0.0)], None
        for _ in range(60):
            ix, iy = lines.index(cur[0]), lines.index(cur[1])
            nb = [(lines[ix + dx], lines[iy + dy]) for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1))
                  if 0 <= ix + dx < len(lines) and 0 <= iy + dy < len(lines)]
            nb = [n for n in nb if n != prev] or nb
            nxt = rng.choice(nb)
            pts.append((nxt[0], nxt[1], 0.0))
            prev, cur = cur, nxt
        plans[r] = densify(pts)
    return plans


def mission_damaged(meta, rng, robots, dwell_s=180.0):
    lines = street_lines(meta["size_m"])
    bmap = {b["id"]: b for b in meta["buildings"]}
    victims = [v for v in meta["victims"]]
    rng.shuffle(victims)
    plans = {}
    for i, r in enumerate(robots):
        mine = victims[i::len(robots)] + victims[:0]
        sx, sy = meta["robot_spawns"][i]
        cur = (min(lines, key=lambda c: abs(c - sx)), min(lines, key=lambda c: abs(c - sy)))
        pts = [(sx, sy, 0.0), (cur[0], cur[1], 0.0)]
        order = mine + [v for v in victims if v not in mine]          # then help elsewhere
        for v in order:
            b = bmap[v["building"]]
            # entry: the street point nearest the building, then straight in
            ex = min(lines, key=lambda c: abs(c - b["x"]))
            ey = min(lines, key=lambda c: abs(c - b["y"]))
            entry = (ex, b["y"]) if abs(ex - b["x"]) < abs(ey - b["y"]) else (b["x"], ey)
            node = (min(lines, key=lambda c: abs(c - entry[0])), min(lines, key=lambda c: abs(c - entry[1])))
            pts += manhattan(cur, node)
            pts += [(entry[0], entry[1], 0.0), (v["x"], v["y"], dwell_s), (entry[0], entry[1], 0.0),
                    (node[0], node[1], 0.0)]
            cur = node
        plans[r] = densify(pts)
    return plans


MISSIONS = {"sweep": mission_sweep, "streets": mission_streets, "damaged": mission_damaged}


# ── the runner ────────────────────────────────────────────────────────────────
class Runner:
    def __init__(self, a):
        self.a = a
        self.world = os.environ.get("SAR_WORLD") or ap.WORLD
        if not self.world.startswith("sar_g3_"):
            sys.exit(f"mission_runner is for the 3GPP worlds (sar_g3_*), not {self.world}")
        self.meta = json.loads((REPO / "worlds/g3" / self.world[7:] / "world_meta.json").read_text())
        self.ground = Ground(self.world)
        self.robots = list(ap.ROBOTS)
        self.spec = ap.ROBOT_SPEC
        self.model = {r: self.spec[r]["model"] for r in self.robots}
        self.rng = random.Random(a.seed)
        self.plans = MISSIONS[a.mission](self.meta, self.rng, self.robots)
        self.wp = {r: 0 for r in self.robots}
        self.dwell_until = {r: 0.0 for r in self.robots}
        self.pose = {}                       # model -> (x, y, z, yaw)
        self.lock = threading.Lock()
        self.running = threading.Event()
        self.events = {r: "" for r in self.robots}
        self.reattaching = {r: False for r in self.robots}
        self.uav_target = (0.0, 0.0, self.ground(0, 0) + HOVER_AGL)
        # what the AI may see (measured KPIs, GPS, midhaul SNR; scripts/ai/)
        from collections import deque
        self.last_kpi = {r: {} for r in self.robots}
        self.last_mh_snr = None
        self.ready_hist = deque(maxlen=120)
        try:
            import midhaul as _mh
            self.gs_xyz = _mh.gs_position(self.world, self.ground)       # the kit's GPS position
        except Exception:                                                  # noqa: BLE001
            self.gs_xyz = None
        self.abort = None
        self.procs = []
        self.log_dir = Path(ap.LOG_DIR)

    # gz transport ---------------------------------------------------------
    def start_gz(self):
        from gz.transport13 import Node
        from gz.msgs10.pose_v_pb2 import Pose_V
        from gz.msgs10.twist_pb2 import Twist
        self.Twist = Twist
        self.node = Node()
        last = [0.0]

        def cb(msg):
            now = time.time()
            if now - last[0] < 0.05:
                return
            last[0] = now
            with self.lock:
                for p in msg.pose:
                    q = p.orientation
                    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
                    self.pose[p.name] = (p.position.x, p.position.y, p.position.z, yaw)
        self.node.subscribe(Pose_V, f"/world/{self.world}/pose/info", cb)
        self.pub = {r: self.node.advertise(f"/model/{self.model[r]}/cmd_vel", Twist) for r in self.robots}

    # robots ---------------------------------------------------------------
    def driver(self):
        while self.running.is_set():
            now = time.time()
            for r in self.robots:
                with self.lock:
                    p = self.pose.get(self.model[r])
                plan = self.plans[r]
                tw = self.Twist()
                if p and self.wp[r] < len(plan) and now >= self.dwell_until[r]:
                    tx, ty, dwell = plan[self.wp[r]]
                    dx, dy = tx - p[0], ty - p[1]
                    if math.hypot(dx, dy) < WP_TOL_M:
                        if dwell > 0:
                            self.dwell_until[r] = now + dwell
                            self.events[r] = f"triage_{dwell:.0f}s"
                        self.wp[r] += 1
                    else:
                        e = (math.atan2(dy, dx) - p[3] + math.pi) % (2 * math.pi) - math.pi
                        tw.angular.z = max(-1.0, min(1.0, 2.0 * e))
                        tw.linear.x = SPEED_MS if abs(e) < 0.6 else 0.15
                self.pub[r].publish(tw)
            time.sleep(0.1)

    # UAV ------------------------------------------------------------------
    def policy_target(self, rng):
        g = self.ground
        if self.a.policy == "hover":
            return (0.0, 0.0, g(0, 0) + HOVER_AGL)
        with self.lock:
            pts = [self.pose[self.model[r]][:2] for r in self.robots if self.model[r] in self.pose]
        if not pts:
            return self.uav_target
        cx = sum(p[0] for p in pts) / len(pts)
        cy = sum(p[1] for p in pts) / len(pts)
        if self.a.policy == "centroid":
            return (cx, cy, g(cx, cy) + HOVER_AGL)
        if self.a.policy == "explore":
            # every EXPLORE_DWELL_S a new point: around the team, varied altitude
            if time.time() >= getattr(self, "_next_explore", 0):
                self._next_explore = time.time() + 45.0
                r_ = rng.uniform(0, 150)
                th = rng.uniform(0, 2 * math.pi)
                x, y = cx + r_ * math.cos(th), cy + r_ * math.sin(th)
                lim = self.meta["size_m"] / 2 - 30
                x, y = max(-lim, min(lim, x)), max(-lim, min(lim, y))
                self._explore = (x, y, g(x, y) + rng.uniform(25, 100))
            return self._explore
        if self.a.policy.startswith("ai"):
            sys.path.insert(0, str(SCRIPTS / "ai"))
            from ai_policy import choose            # scripts/ai/ai_policy.py
            return choose(self)
        raise SystemExit(f"unknown policy {self.a.policy}")

    def uav_loop(self):
        if os.environ.get("SAR_UAV", "px4") != "px4":
            return
        from uav_px4_client import Px4UavClient
        self.uav = Px4UavClient(telemetry_csv=str(self.log_dir / f"px4_telemetry_{self.a.run_id}.csv"),
                                log=lambda m: print(m, flush=True))
        self.uav.engage()
        rng = random.Random(self.a.seed * 7919 + 11)
        while self.running.is_set():
            t = self.policy_target(rng)
            self.uav_target = t
            with self.lock:
                cur = self.pose.get("sar_uav")
            if cur and math.dist(cur[:3], t) > 1.5:
                # short legs, so a new target is taken every few seconds
                d = math.dist(cur[:3], t)
                k = min(1.0, 30.0 / d)
                leg = tuple(cur[i] + (t[i] - cur[i]) * k for i in range(3))
                try:
                    self.uav.goto(*leg)
                except Exception as e:                           # noqa: BLE001
                    print(f"[uav] goto failed: {e}", flush=True)
            else:
                time.sleep(UAV_PERIOD_S)

    # watchdog (same safeguards as auto_patrol: sustained loss, uplink
    # corroboration, targeted re-attach, abort after repeated failures) ------
    def watchdog(self):
        bad_since = {r: None for r in self.robots}
        fails = {r: 0 for r in self.robots}
        told = {r: False for r in self.robots}        # "searching" announced once per episode
        while self.running.is_set():
            for r in self.robots:
                m = self.model[r]
                st = self.c2.stats(r, window_s=5.0)
                tun_gone = not ap._tun_present(ap.UE_TUN_OF[m], ap.NS_OF[m])
                if tun_gone and ap._tun_in_root(ap.UE_TUN_OF[m]):
                    ok, _ = ap._rehome_tuns("stranded TUN", robots=[r])
                    if ok:
                        bad_since[r] = None
                        continue
                dead = tun_gone or (st["n"] > 0 and st["deliv_pct"] == 0.0)
                if not dead:
                    bad_since[r] = None
                    told[r] = False
                    if st["deliv_pct"] and st["deliv_pct"] > 50:
                        fails[r] = 0
                    continue
                if bad_since[r] is None:
                    bad_since[r] = time.time()
                    continue
                ss = sync_state().get(r)
                searching = bool(ss and ss["searching"]) and subprocess.run(
                    ["pgrep", "-f", ap.UE_CONF[m]], capture_output=True).returncode == 0
                if not (tun_gone and not searching) and time.time() - bad_since[r] < RLF_CONFIRM_S:
                    continue
                # 15 Nov: a UE that is alive and searching recovers by itself
                # once coverage returns (the bridge's sync assist handles the
                # emulator's re-acquisition gap); relaunching it only makes it
                # worse (a fresh attach needs even more SINR). Restart only if
                # it has searched for SEARCH_RESTART_S while eligible for the
                # assist, i.e. the UE itself is stuck.
                if searching and not (
                        ss["eligible"] and ss["searching_s"] >= SEARCH_RESTART_S):
                    if not told[r]:
                        told[r] = True
                        print(f"[watchdog] {r}: UE searching ({ss['searching_s']:.0f}s, "
                              f"{'assist' if ss['assist'] else 'coverage hole'}) — no restart", flush=True)
                    self.events[r] = "searching"
                    continue
                if not tun_gone and ap.run_ping(ap.UE_TUN_OF[m], ap.UE_TEST_IP_OF[m], ap.NS_OF[m])[3] < 100.0:
                    bad_since[r] = None                          # uplink alive: not an RLF
                    continue
                self.reattaching[r] = True
                self.events[r] = "reattaching"
                print(f"[watchdog] {r}: sticky RLF — re-attaching its UE", flush=True)
                ok, detail = ap.reattach_ue(m)
                self.reattaching[r] = False
                self.events[r] = ("rlf_recovered" if ok else "reattach_failed") + \
                    f"_{time.time() - bad_since[r]:.0f}s"
                print(f"[watchdog] {r}: {self.events[r]} ({detail})", flush=True)
                bad_since[r] = None
                fails[r] = 0 if ok else fails[r] + 1
                if fails[r] >= RLF_MAX_FAILURES:
                    self.abort = f"{r}: {fails[r]} failed re-attaches"
                    self.running.clear()
                    return
            time.sleep(3.0)

    # streams --------------------------------------------------------------
    def sudo_popen(self, cmd, log):
        p = subprocess.Popen(["sudo", "-S", "-p", ""] + cmd, stdin=subprocess.PIPE,
                             stdout=open(log, "wb"), stderr=subprocess.STDOUT, start_new_session=True)
        p.stdin.write((ap.SUDO_PASS + "\n").encode()); p.stdin.flush()
        self.procs.append(p)
        return p

    def start_streams(self):
        for r in self.robots:
            self.sudo_popen(["ip", "netns", "exec", self.spec[r]["ns"], sys.executable,
                             str(HERE / "c2_probe.py"), "respond", r], f"/tmp/c2_respond_{r}.log")
        self.c2 = C2Prober(self.robots, {r: self.spec[r]["ue_ip"] for r in self.robots})
        self.c2.start()
        from sensor_streams import SensorStreams
        self.sensors = SensorStreams(self.robots, self.spec, self.a.run_id, self.log_dir,
                                     sudo_pass=ap.SUDO_PASS, world=self.world)
        self.sensors.start()
        from video_streams import VideoStreams
        self.video = VideoStreams(self.robots, self.spec, sudo_pass=ap.SUDO_PASS, netns=True)
        self.video.start()
        self.procs.append(subprocess.Popen(
            [sys.executable, str(SCRIPTS / "fast_radio_sampler.py"), "--rate", "10", "--run-id",
             self.a.run_id, "--seed", str(self.a.seed), "--terrain", self.world],
            stdout=open(f"/tmp/fastradio_{self.a.run_id}.log", "wb"), stderr=subprocess.STDOUT,
            start_new_session=True))
        self.mac = MacStats(self.robots, {r: self.spec[r]["log"] for r in self.robots})
        # Robot-side QoS (user option 3, 14 Nov): delay-adaptive uplink shaper
        # with strict priority for C2, telemetry, LiDAR and thermal over video
        # (scripts/adaptive_uplink_cap.py; ceiling raised for adaptive video).
        # Keeps the backlog in the robot's kernel, where priority works, not in
        # the modem's queue, as a 5QI-prioritised QoS flow would.
        if self.a.qos == "on":
            self.sudo_popen(["env", "SAR_UL_CAP_HI_KBIT=12000", "SAR_UL_CAP_START_KBIT=2000",
                             "SAR_UL_CAP_VIDEO_QLEN=300",
                             sys.executable, str(SCRIPTS / "adaptive_uplink_cap.py"),
                             str(self.a.duration + 120), str(self.log_dir / f"ulcap_{self.a.run_id}.csv")],
                            f"/tmp/ulcap_{self.a.run_id}.log")

    def video_last(self, r, window_s=3.0, stale_s=3.0):
        """Mean of the video collector rows of the last window_s seconds.
        A collector that stopped writing (link dead) reads as 0 delivered,
        never as its last value (VideoStreams.sample averages the last rows
        whatever their age: it reported 6.98 Mb/s for 3 min of outage)."""
        path = f"/tmp/video_{r}.csv"
        try:
            with open(path, "rb") as f:
                f.seek(0, 2)
                f.seek(max(0, f.tell() - 6000))
                lines = f.read().decode(errors="ignore").splitlines()[1:]
        except OSError:
            return {}
        now = time.time()
        vals = []
        for ln in lines:
            c = next(csv.reader([ln]))
            if len(c) < 9 or c[0] == "timestamp":
                continue
            try:
                t = datetime.fromisoformat(c[0]).timestamp()
            except ValueError:
                continue
            if now - t <= window_s:
                vals.append((float(c[2] or 0), float(c[3] or 0), self._f(c[5])))
        if not vals:
            return {"goodput_mbps": 0.0, "frame_delivery_pct": 0.0, "latency_ms": None}
        lat = [v[2] for v in vals if v[2] is not None]
        return {"goodput_mbps": round(sum(v[0] for v in vals) / len(vals), 3),
                "frame_delivery_pct": round(sum(v[1] for v in vals) / len(vals), 1),
                "latency_ms": round(sum(lat) / len(lat), 1) if lat else None}

    def sensor_last(self, r):
        """Latest row per stream from the robot's sensor collector CSV."""
        path = self.log_dir / f"sensors_{self.a.run_id}_{r}.csv"
        out = {}
        try:
            with open(path, "rb") as f:
                f.seek(0, 2)
                f.seek(max(0, f.tell() - 4000))
                lines = f.read().decode(errors="ignore").splitlines()[1:]
        except OSError:
            return out
        # columns by NAME (sensor_collector.py header), never by position
        hdr = SENSOR_COLS
        for ln in lines:
            c = ln.split(",")
            if len(c) == len(hdr):
                d = dict(zip(hdr, c))
                out[d["stream"]] = {"deliv": d["delivery_pct"], "lat": d["latency_ms"], "aoi": d["aoi_ms"]}
        return out

    # per-second log ---------------------------------------------------------
    def header(self):
        h = ["timestamp", "t_s", "uav_x", "uav_y", "uav_z", "uav_agl", "tgt_x", "tgt_y", "tgt_z",
             "mh_up", "mh_snr_db", "mh_mcs", "mh_rate_mbit"]
        for r in self.robots:
            h += [f"{r}_{k}" for k in ("x", "y", "z", "wp", "event", "c2_n", "c2_deliv_pct", "c2_p50_ms",
                                       "c2_p95_ms", "c2_p99_ms", "c2_dl_deliv_pct", "c2_dl_p95_ms", "c2_dl_p99_ms",
                                       "c2_ul_p95_ms", "telem_aoi_ms", "telem_deliv_pct",
                                       "lidar_deliv_pct", "thermal_deliv_pct", "vid_mbps", "vid_frames_pct",
                                       "vid_latency_ms")]
            h += [f"{r}_mac_{k}" for k in MAC_FIELDS]
            h += [f"{r}_duty_ready"]
        return h + ["all_ready", "n_ready"]

    @staticmethod
    def _f(v):
        try:
            return float(v)
        except (TypeError, ValueError):
            return None

    def row(self, t0):
        now = time.time()
        with self.lock:
            u = self.pose.get("sar_uav", (None, None, None, 0))
            poses = {r: self.pose.get(self.model[r]) for r in self.robots}
        mh = {}
        try:
            mh = json.load(open("/tmp/sar_midhaul.json"))
        except (OSError, ValueError):
            pass
        mac = self.mac.read()
        agl = round(u[2] - self.ground(u[0], u[1]), 2) if u[0] is not None else ""
        row = [datetime.now(timezone.utc).isoformat(), round(now - t0, 1),
               *(round(v, 2) if v is not None else "" for v in u[:3]), agl,
               *(round(v, 1) for v in self.uav_target),
               int(mh.get("up", 0)) if mh else "", mh.get("snr_db", ""), mh.get("mcs", ""), mh.get("rate_mbit", "")]
        n_ready = 0
        for r in self.robots:
            p = poses[r] or ("", "", "", 0)
            c2 = self.c2.stats(r)
            s = self.sensor_last(r)
            v = self.video_last(r)
            f = self._f
            tel, lid, the = s.get("telemetry", {}), s.get("lidar", {}), s.get("thermal", {})
            ready = (c2["dl_deliv_pct"] is not None and c2["dl_deliv_pct"] >= DUTY["c2_dl_deliv"]
                     and c2["dl_p95"] is not None and c2["dl_p95"] <= DUTY["c2_dl_p95"]
                     and f(tel.get("aoi")) is not None and f(tel.get("aoi")) <= DUTY["aoi_ms"]
                     and (f(lid.get("deliv")) or 0) >= DUTY["sens_deliv"]
                     and (f(the.get("deliv")) or 0) >= DUTY["sens_deliv"]
                     and (v.get("goodput_mbps") or 0) >= DUTY["vid_mbps"]
                     and (v.get("frame_delivery_pct") or 0) >= DUTY["vid_frames"])
            n_ready += int(ready)
            row += [*(round(x, 2) if isinstance(x, float) else x for x in p[:3]), self.wp[r],
                    self.events[r], c2["n"], c2["deliv_pct"] if c2["deliv_pct"] is not None else "",
                    *(c2[k] if c2[k] is not None else "" for k in ("p50", "p95", "p99", "dl_deliv_pct",
                                                                    "dl_p95", "dl_p99", "ul_p95")),
                    tel.get("aoi", ""), tel.get("deliv", ""), lid.get("deliv", ""), the.get("deliv", ""),
                    *(v.get(k) if v.get(k) is not None else "" for k in ("goodput_mbps", "frame_delivery_pct",
                                                                          "latency_ms"))]
            m = mac.get(r, {})
            row += [m.get(k, "") if m.get(k) is not None else "" for k in MAC_FIELDS]
            row += [int(ready)]
            kpi = {"c2_deliv_pct": c2["dl_deliv_pct"], "c2_p95_ms": c2["p95"], "c2_dl_p95_ms": c2["dl_p95"],
                   "telem_aoi_ms": f(tel.get("aoi")), "vid_mbps": v.get("goodput_mbps"),
                   "duty_ready": int(ready)}
            kpi.update({f"mac_{k}": m.get(k) for k in MAC_FIELDS})
            self.last_kpi[r] = kpi
            self.events[r] = ""
        self.last_mh_snr = mh.get("snr_db") if mh else None
        self.ready_hist.append((now, n_ready))
        return row + [int(n_ready == len(self.robots)), n_ready]

    # main -------------------------------------------------------------------
    def run(self):
        self.log_dir.mkdir(parents=True, exist_ok=True)
        setup = {"run_id": self.a.run_id, "world": self.world, "mission": self.a.mission,
                 "policy": self.a.policy, "seed": self.a.seed, "duration_s": self.a.duration,
                 "robot_qos": self.a.qos,
                 "rubble_db": float(os.environ.get("SAR_RUBBLE_DB", "0")), "duty_default": DUTY,
                 "speed_ms": SPEED_MS, "hover_agl_m": HOVER_AGL, "warmup_s": WARMUP_S,
                 "waypoints": {r: len(p) for r, p in self.plans.items()},
                 "started_utc": datetime.now(timezone.utc).isoformat()}
        try:
            import run_setup
            setup["stack"] = run_setup.describe()
        except Exception as e:                                   # noqa: BLE001
            setup["stack"] = f"unavailable: {e}"
        (self.log_dir / f"mission_{self.a.run_id}.json").write_text(json.dumps(setup, indent=1, default=str))
        self.running.set()
        self.start_gz()
        self.start_streams()
        for fn in (self.driver, self.uav_loop, self.watchdog):
            threading.Thread(target=fn, daemon=True).start()
        t0 = time.time()
        out = self.log_dir / f"mission_{self.a.run_id}.csv"
        print(f"[mission] {self.world} {self.a.mission} policy={self.a.policy} seed={self.a.seed} "
              f"{self.a.duration}s -> {out}", flush=True)
        with open(out, "w", newline="") as fh:
            w = csv.writer(fh)
            w.writerow(self.header())
            nxt = t0 + 1.0
            while self.running.is_set() and time.time() - t0 < self.a.duration:
                time.sleep(max(0.0, nxt - time.time()))
                nxt += 1.0
                try:
                    r = self.row(t0)
                    w.writerow(r)
                    fh.flush()
                    if int(r[1]) % 30 == 0:
                        print(f"[mission] t={r[1]:.0f}s all_ready={r[-2]} n_ready={r[-1]}", flush=True)
                except Exception as e:                           # noqa: BLE001
                    print(f"[mission] row failed: {e}", flush=True)
        self.stop()
        if self.abort:
            print(f"[mission] ABORTED: {self.abort}", flush=True)
            sys.exit(2)
        print("[mission] done", flush=True)

    def stop(self):
        self.running.clear()
        try:
            self.c2.stop()
        except Exception:                                        # noqa: BLE001
            pass
        for x in (getattr(self, "video", None), getattr(self, "sensors", None)):
            try:
                x and x.stop()
            except Exception:                                    # noqa: BLE001
                pass
        for p in self.procs:
            try:
                os.killpg(p.pid, 15)
            except Exception:                                    # noqa: BLE001
                pass
        subprocess.run(["sudo", "-S", "-p", "", "pkill", "-f", "mission/c2_probe.py respond"],
                       input=(ap.SUDO_PASS + "\n").encode(), capture_output=True)
        try:
            tw = self.Twist()
            for r in self.robots:
                self.pub[r].publish(tw)
        except Exception:                                        # noqa: BLE001
            pass


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--mission", choices=list(MISSIONS), required=True)
    p.add_argument("--policy", choices=["hover", "centroid", "explore", "ai", "ai_offline", "ai_online"],
                   required=True)
    p.add_argument("--duration", type=int, default=1200)
    p.add_argument("--seed", type=int, required=True)
    p.add_argument("--run-id", required=True)
    p.add_argument("--qos", choices=["on", "off"], default="on",
                   help="robot-side priority shaping of C2/telemetry/sensors over video")
    a = p.parse_args()
    run = Runner(a)
    signal.signal(signal.SIGTERM, lambda *_: run.running.clear())
    run.run()


if __name__ == "__main__":
    main()
