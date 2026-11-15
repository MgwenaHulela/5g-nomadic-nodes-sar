#!/usr/bin/env python3
"""
Channel Bridge — Nhlanhla Makhubela, UCT MSc 2026

Reads live UAV / UGV poses directly from gz-transport, computes A2G path loss
with FSPL + LoS/NLoS sigmoid model, and pushes runtime channel parameters into
OAI gNB/UE processes via telnet `channelmod modify`.

RF effects simulated:
  - Path loss (FSPL + LoS/NLoS excess) — via ploss_dB
  - Multipath fading (TDL-D for LoS, TDL-A for NLoS) — via type
  - Doppler-like temporal decorrelation — via forgetfact (mapped from velocity)
  - Propagation delay — via offset (samples from distance)
  - Thermal noise floor — via noise_power_dB (constant)

Model index mapping:
  gNB   (127.0.0.1:9091)  model 1 = rfsimu_channel_ue0 (alpha UL)
  gNB   (127.0.0.1:9091)  model 2 = rfsimu_channel_ue1 (bravo UL)
  UE alpha (127.0.0.1:9092) model 0 = rfsimu_channel_enB0 (DL)
  UE bravo (127.0.0.1:9093) model 0 = rfsimu_channel_enB0 (DL)
"""

import argparse
import csv
import json
import math
import os
import random
import re
import socket
import subprocess
import sys
import time
from datetime import datetime
from collections import defaultdict

from gz.transport13 import Node as GzNode
from gz.msgs10.pose_v_pb2 import Pose_V

# ── Path loss model ──────────────────────────────────────────────────────────
FREQ_GHZ = 3.31968
UE_HEIGHT = 0.5
UAV_DEFAULT_H = 30.0
A_COEFF = 9.61
B_COEFF = 0.16
ETA_LOS = 1.0
ETA_NLOS = 20.0

# Log-normal shadow fading (Gaussian in dB) layered on top of the mean A2G
# path loss. The pure geometry gives a clean, noise-free loss; real urban
# shadowing has several dB of spread, and NLoS scenes shadow harder than
# LoS (rooftop diffraction + clutter depth).
#
# Crucially the fade is correlated over DISTANCE, not time: a receiver that
# stops moving keeps a constant shadow offset (Gudmundson model, corr =
# exp(-d_moved / d_corr)). Driving it off wall-clock ticks instead made a
# stationary robot's loss flicker every tick — the "metrics coming and
# going" symptom. d_corr is the decorrelation length (tens of m in cities).
SHADOW_SIGMA_LOS = 2.0    # dB, 1-sigma shadowing with clear line of sight
SHADOW_SIGMA_NLOS = 5.0   # dB, 1-sigma shadowing when a building blocks
SHADOW_DCORR_M = 20.0     # m, shadow-fading decorrelation distance


def a2g_path_loss(d_horiz, h_uav, h_ue=UE_HEIGHT, freq_ghz=FREQ_GHZ,
                  los_blocked=None, excess_db=0.0):
    """A2G path loss = FSPL + LoS/NLoS excess + terrain excess.

    los_blocked=None (open-field): LoS *probability* from the elevation
    angle (Al-Hourani sigmoid), the graded model used for the LoS study.
    los_blocked=True/False (urban/forest/hills/indoor): LoS is
    *deterministic* — set by a geometric check of whether an obstacle
    blocks the UAV->UE ray. This is what makes each world's obstacles
    genuinely shadow the link, so that climbing the UAV to clear a
    rooftop / ridge / canopy restores LoS.
    excess_db: extra attenuation from graded terrain clutter — foliage
    depth (Weissberger), terrain diffraction (knife-edge), or building
    penetration — layered on top of the FSPL+LoS/NLoS baseline. This is
    what lets forest/hills/indoor worlds add *continuous* loss instead
    of only a binary block.
    """
    d_3d = math.sqrt(d_horiz ** 2 + (h_uav - h_ue) ** 2)
    d_3d = max(d_3d, POSITION_MIN_D)
    fspl = 20 * math.log10(d_3d) + 20 * math.log10(freq_ghz * 1e9) - 147.55
    theta = math.degrees(math.atan2(h_uav - h_ue, max(d_horiz, 0.1)))
    if los_blocked is None:
        los_p = 1.0 / (1.0 + A_COEFF * math.exp(-B_COEFF * (theta - A_COEFF)))
    else:
        los_p = 0.0 if los_blocked else 1.0
    pl = fspl + los_p * ETA_LOS + (1.0 - los_p) * ETA_NLOS + excess_db
    return pl, los_p, d_3d, theta


# ── Channel type selection ───────────────────────────────────────────────────
def select_channel_type(los_p):
    """TDL-D (LoS) for elevation > threshold, TDL-A (NLoS) otherwise."""
    return "TDL_D" if los_p > 0.5 else "TDL_A"


# ── Small-scale fading (SAR_CHANNEL) ─────────────────────────────────────────
# SAR_CHANNEL=awgn (default): no fading, as in every run before 2026-11-13.
#   NOTE: until then this bridge LOGGED ch_type TDL_D/TDL_A and a forgetfact
#   in channel_bridge_log.csv but never applied them; every link was AWGN.
#   From now on those two columns log what is actually applied.
# SAR_CHANNEL=flat: every link 1-tap Rayleigh1, driven exactly like tdl below
#   (riceanf for LoS/NLoS, forgetf for Doppler) but with no delay spread.
#   tdl segfaults the UE at OAI 09c9bb998f, so flat is the usable mode.
# SAR_CHANNEL=tdl: restart_ran.sh starts every link as 3GPP TDL-A with
#   SAR_TDL_DS_NS delay spread, and sets SAR_RFSIM_REGEN_US so the patched
#   rfsim (oai_patches/rfsim_fading_regen.patch) redraws the fading every
#   REGEN interval. This bridge then drives, per link, at runtime:
#     riceanf  scattered-power fraction 1/(1+K), K = los_p * K_LOS: Rayleigh
#              (1.0) when blocked, Rician with TDL-D's K-factor in clear LoS
#              (OAI adds the LoS ray to the first tap whenever riceanf < 1)
#     forgetf  J0(2 pi fD T)^2: OAI blends draws as sqrt(ff)*old +
#              sqrt(1-ff)*new, so sqrt(ff) is the per-redraw correlation, and
#              Jakes' model gives J0(2 pi fD T) for redraw interval T.
#              fD = (robot speed + UAV speed) * fc / c, floored at FD_MIN_HZ.
#   Applied values per link go to logs/channel_fading_log.csv.
CHANNEL_MODE = os.environ.get("SAR_CHANNEL", "awgn")
FC_HZ = 3.31968e9                 # carrier, -C in restart_ran.sh UE_ARGS
REGEN_S = float(os.environ.get("SAR_RFSIM_REGEN_US", "1000")) * 1e-6
K_LOS_DB = 13.3                   # TDL-D K-factor, 3GPP TR 38.901 Tab. 7.7.2-4 [VERIFY]
FD_MIN_HZ = 1.0                   # residual Doppler of a static link (assumption)
FADING_LOG = os.path.expanduser("~/sar_sim/logs/channel_fading_log.csv")


def _j0(x):
    """Bessel J0 (scipy if present, else its power series; x is small here)."""
    try:
        from scipy.special import j0
        return float(j0(x))
    except ImportError:
        term, total, k = 1.0, 1.0, 0
        while abs(term) > 1e-12 and k < 60:
            k += 1
            term *= -(x * x / 4.0) / (k * k)
            total += term
        return total


def fading_params(los_p, speed_sum_ms, k_db=None):
    """(riceanf, forgetf, fD_Hz) for one link. k_db: the scenario's LoS
    K-factor (3GPP worlds: TR 38.901 Table 7.5-6); default K_LOS_DB."""
    k_lin = max(0.0, min(1.0, los_p)) * 10 ** ((K_LOS_DB if k_db is None else k_db) / 10.0)
    riceanf = 1.0 / (1.0 + k_lin)
    fd = max(FD_MIN_HZ, speed_sum_ms * FC_HZ / SPEED_OF_LIGHT)
    ff = max(0.0, min(1.0, _j0(2 * math.pi * fd * REGEN_S) ** 2))
    return riceanf, ff, fd


class TickSpeed:
    """Speed = displacement between bridge ticks / the tick interval.
    Drives both the shadow-fading correlation and the Doppler. Replaced
    compute_speed() on 2026-11-13, which divided the displacement between
    the last TWO pose messages by the time since the LATEST one (noisy,
    biased upwards; docs/CHANNEL_MODEL_NOTES_20261113.md section 2). Runs
    before this change had faster-changing shadowing than intended."""
    def __init__(self):
        self.last = {}

    def __call__(self, name, pos, now):
        prev = self.last.get(name)
        self.last[name] = (pos, now)
        if not prev or now - prev[1] <= 0:
            return 0.0
        (px, py, pz), pt = prev
        v = math.hypot(pos[0] - px, pos[1] - py, pos[2] - pz) / (now - pt)
        # A patrol teleport (start positions, resets) moves a model ~85 m in
        # one tick: read as 1300-2000 Hz Doppler, it scrambled that link's
        # fading state 10 times in the 14 Nov final test. Nothing here moves
        # faster than PX4's ~12 m/s, so treat > 30 m/s as a teleport.
        return 0.0 if v > TELEPORT_MS else v


TELEPORT_MS = 30.0


# ── Velocity -> forgetfact mapping ───────────────────────────────────────────
# Higher velocity -> lower forgetfact -> faster channel decorrelation (Doppler)
def velocity_to_forgetfact(speed_ms, dt=0.5):
    if speed_ms < 1.0:
        return 0.99
    elif speed_ms > 30.0:
        return 0.50
    else:
        # Linear mapping: 1 m/s -> 0.99, 30 m/s -> 0.50
        return max(0.50, 0.99 - (speed_ms - 1.0) * (0.49 / 29.0))


# ── Distance -> delay offset (samples) ───────────────────────────────────────
# OAI sample rate: 30.72 Msps (for 106 PRB at 30 kHz SCS)
# delay_samples = distance_m / c * sample_rate
SAMPLERATE_HZ = 30.72e6
SPEED_OF_LIGHT = 3e8


def distance_to_offset(d_3d):
    delay_s = d_3d / SPEED_OF_LIGHT
    return int(delay_s * SAMPLERATE_HZ)


# ── Runtime config ───────────────────────────────────────────────────────────
REFERENCE_HORIZ_DISTANCE_M = 50.0
EMA_ALPHA = 0.3

MODEL_MAP = {
    # name: (telnet_port, model_index, baseline_ploss_dB)
    # gNB model 0 = rfsimu_channel_enB0 (owner: not set — unused), 1 = ue0 (alpha UL), 2 = ue1 (bravo UL)
    #
    # Baselines recalibrated 2026-07-11 for TRUE attenuation semantics
    # (see the sign note at the telnet send): with noise_power_dB = -40,
    # the link is healthy at 0 dB attenuation and dies at ~35 dB.
    # Alpha UL 8 + distance delta (0..~27 dB over 10-190 m) spans
    # healthy -> cliff like the original design; bravo +5 dB weaker.
    # 4-robot testbed (2026-10-19). gNB-side index is the modellist_sar
    # position in gnb.sa.band78.rfsim.conf: 1=ue0, 2=ue1, 3=ue2, 4=ue3.
    # Each UE's DL model lives in its own process, so index is always 0 and
    # the telnet PORT distinguishes them (9092..9095, matching each
    # nrue_*.conf listenport).
    #
    # Baselines give four distinct link qualities so that a soft-min over
    # robots (brief 5.3) is a meaningful objective rather than a near-tie:
    # alpha strongest, then charlie, bravo, delta weakest. DL sits 5 dB
    # below UL throughout, matching DL_UL_OFFSET in auto_patrol.py.
    "gnb_ue0_alpha_ul":   (9091, 1,  8.0),
    "gnb_ue1_bravo_ul":   (9091, 2, 13.0),
    "gnb_ue2_charlie_ul": (9091, 3, 10.0),
    "gnb_ue3_delta_ul":   (9091, 4, 15.0),
    "ue_alpha_dl":        (9092, 0,  3.0),
    "ue_bravo_dl":        (9093, 0,  8.0),
    "ue_charlie_dl":      (9094, 0,  5.0),
    "ue_delta_dl":        (9095, 0, 10.0),
}

PLOSS_MIN, PLOSS_MAX = 0.0, 45.0
# 3GPP worlds: link-budget calibration (15 Nov 2026, user-approved;
# docs/UE_RECOVERY_DIAGNOSIS_20261115.md section 5). OAI holds an attached
# link to ~28 dB ploss (K 7 dB); that is mapped to a real NR cliff of
# SNR ~ -3 dB [VERIFY]. With 30 dBm UAV gNB, 0 dBi, 38.2 MHz, UE NF 7 dB
# [VERIFY]: SNR = 121 - PL, cliff at PL ~ 124 dB, so DL ploss = PL - 96.
# UL is weaker by UL_OFFSET (UE 23 dBm vs gNB 30 dBm, NF difference) [VERIFY].
# No per-robot baselines: robots differ only by geometry.
PL_CAL_DB = float(os.environ.get("SAR_PL_CAL_DB", "96"))
UL_OFFSET_DB = float(os.environ.get("SAR_UL_OFFSET_DB", "5"))
MAX_DELTA_DB = 50.0  # allow full A2G range for ML training
POSITION_MIN_D = 1.0
POSITION_MAX_JUMP_M = 200.0  # reject pose jumps >200m (Gazebo glitch filter)
CHANGE_THRESHOLD_DB = 0.5
UPDATE_INTERVAL_S = 0.5
NOISE_POWER_DB = -6.0
DS_TDL_DEFAULT = 50e-9  # 50 ns RMS delay spread

CSV_PATH = os.path.expanduser("~/sar_sim/logs/channel_bridge_log.csv")


# ── Persistent telnet connections ────────────────────────────────────────────
class TelnetLink:
    def __init__(self, port, host="127.0.0.1"):
        self.host = host
        self.port = port
        self.sock = None

    def connect(self):
        try:
            self.sock = socket.create_connection((self.host, self.port), timeout=2)
            self.sock.settimeout(1)
            try:
                self.sock.recv(4096)
            except socket.timeout:
                pass
            return True
        except OSError as e:
            print(f"[telnet:{self.port}] connect failed: {e}")
            self.sock = None
            return False

    def send(self, cmd):
        if self.sock is None:
            if not self.connect():
                return False
        try:
            self.sock.sendall((cmd + "\n").encode())
            try:
                self.sock.recv(4096)
            except socket.timeout:
                pass
            return True
        except OSError as e:
            print(f"[telnet:{self.port}] send failed ({e}), will reconnect")
            self.sock = None
            return False

    def query(self, cmd, wait=1.5):
        """Send a command and collect the multi-line reply."""
        if self.sock is None and not self.connect():
            return ""
        try:
            self.sock.sendall((cmd + "\n").encode())
            time.sleep(wait)
            out = b""
            try:
                while True:
                    chunk = self.sock.recv(4096)
                    if not chunk:
                        break
                    out += chunk
            except socket.timeout:
                pass
            return out.decode(errors="replace")
        except OSError:
            self.sock = None
            return ""


# ── Pose data ────────────────────────────────────────────────────────────────
def _detect_world():
    env = os.environ.get("SAR_WORLD")
    if env:
        return env
    try:
        out = subprocess.run(["gz", "topic", "-l"], capture_output=True,
                             text=True, timeout=5).stdout
        m = re.search(r"/world/([^/]+)/pose/info", out)
        if m:
            return m.group(1)
    except Exception:
        pass
    return "sar_open_field"


WORLD = _detect_world()
POSE_TOPIC = f"/world/{WORLD}/pose/info"

# ── Per-world terrain coupling ───────────────────────────────────────────────
# Each world defines world_channel(uav, ue) -> (los_blocked, excess_db):
#   los_blocked: True/False forces deterministic NLoS/LoS; None keeps the
#                open-field probabilistic elevation-angle model.
#   excess_db:   graded extra attenuation from terrain clutter (foliage
#                depth, terrain diffraction, building penetration) added on
#                top of FSPL+LoS/NLoS.
# The obstacle geometry is imported from a shared module that ALSO drives
# the world SDF generator, so the radio and the visuals agree on where the
# trees / hills / walls are. Open-field is the graded-probability baseline.
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "worlds"))

# Real-terrain sites (upgrade 5, worlds/sites/make_site.py): SAR_WORLD =
# sar_site_<name>. The large-scale channel comes from Sionna RT ray tracing
# over the site's terrain and buildings (scripts/sionna_rt/rt_service.py, run
# as a child: its packages are private), replacing the statistical path loss,
# excess loss and shadowing; LoS (for the fading's Rician factor) is whether a
# direct ray exists.
RT_SITE = WORLD[len("sar_site_"):] if WORLD.startswith("sar_site_") else None


class RtService:
    def __init__(self, site):
        here = os.path.dirname(os.path.abspath(__file__))
        env = dict(os.environ, PYTHONPATH=os.path.join(here, ".sionna_pylib"),
                   PYTHONNOUSERSITE="1")
        self.p = subprocess.Popen(
            [sys.executable, "-W", "ignore", os.path.join(here, "scripts/sionna_rt/rt_service.py"), site],
            stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL,
            text=True, bufsize=1, env=env)
        ready = json.loads(self.p.stdout.readline() or "{}")
        if not ready.get("ready"):
            raise SystemExit(f"FATAL: Sionna RT service for site {site} failed to start")
        print(f"[rt] Sionna RT service ready for site {site}", flush=True)

    def query(self, uav, rx):
        self.p.stdin.write(json.dumps({"uav": list(uav), "rx": rx}) + "\n")
        self.p.stdin.flush()
        rep = json.loads(self.p.stdout.readline() or '{"ok": false, "error": "service died"}')
        if not rep.get("ok"):
            raise RuntimeError(rep.get("error"))
        return rep


RX_ANTENNA_M = 0.3          # robot antenna above its pose origin (site worlds)

# Foliage on real-terrain sites: ray tracing only sees meshes, so a forested
# site (site.json foliage_canopy_m > 0, e.g. Knysna) adds Weissberger loss
# for the length of the UAV->robot ray inside the canopy layer (ground up to
# canopy height), the same model as the sar_forest world.
SITE_CANOPY_M = 0.0
if RT_SITE:
    sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "scripts"))
    from site_ground import Ground
    _site_ground = Ground(WORLD)
    _sj = json.load(open(os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                      "worlds/sites", RT_SITE, "site.json")))
    SITE_CANOPY_M = float(_sj.get("foliage_canopy_m", 0.0) or 0.0)
    if SITE_CANOPY_M > 0:
        from forest_trees import foliage_loss_db, DEPTH_NLOS_M

        def canopy_depth(p0, p1, step=1.0):
            n = max(2, int(math.dist(p0, p1) / step))
            inside = 0
            for k in range(n):
                t = (k + 0.5) / n
                x, y, z = (p0[i] + t * (p1[i] - p0[i]) for i in range(3))
                if 0.0 <= z - _site_ground(x, y) <= SITE_CANOPY_M:
                    inside += 1
            return inside * math.dist(p0, p1) / n
        print(f"[rt] site foliage: canopy {SITE_CANOPY_M:.0f} m over the whole square "
              f"(Weissberger)", flush=True)

if RT_SITE:
    def world_channel(uav, ue):          # unused: ray tracing decides
        return None, 0.0

elif WORLD == "sar_urban":
    from urban_buildings import any_blocked, BUILDINGS

    def world_channel(uav, ue):
        return (any_blocked(uav, ue), 0.0)
    print(f"[urban] NLoS active — {len(BUILDINGS)} buildings drive LoS/NLoS")

elif WORLD == "sar_forest":
    from forest_trees import foliage_depth, foliage_loss_db, TREES, DEPTH_NLOS_M

    def world_channel(uav, ue):
        depth = foliage_depth(uav, ue)
        return (depth >= DEPTH_NLOS_M, foliage_loss_db(depth))
    print(f"[forest] foliage attenuation active — {len(TREES)} trees "
          f"(Weissberger, NLoS >= {DEPTH_NLOS_M} m canopy)")

elif WORLD == "sar_hills":
    from terrain_hills import terrain_diffraction_db, HILLS, DIFFRACTION_NLOS_DB

    def world_channel(uav, ue):
        loss = terrain_diffraction_db(uav, ue)
        return (loss >= DIFFRACTION_NLOS_DB, loss)
    print(f"[hills] terrain diffraction active — {len(HILLS)} hills "
          f"(ITU-R P.526 knife-edge, NLoS >= {DIFFRACTION_NLOS_DB} dB)")

elif WORLD == "sar_indoor":
    from indoor_building import indoor_loss, WALLS

    def world_channel(uav, ue):
        return indoor_loss(uav, ue)   # (blocked, excess_db)
    print(f"[indoor] building-penetration active — {len(WALLS)} walls "
          f"(roof + per-wall loss when the robot is inside)")

else:
    def world_channel(uav, ue):
        return (None, 0.0)

# {model_name: (x, y, z)}
positions = {}
prev_types = {}      # track last channel type sent to avoid redundant type changes

# Models spawned via EntityFactory with an explicit name: override, so
# pose/info reports them under exactly these names (nested x500_base /
# turtlebot3_burger entities are merged into the wrapper and don't appear).
# Robot roster. Order matters: it fixes the per-UE column order in the CSV
# and the order ue_data is built. SAR_ROBOTS overrides it, so a 2-robot run
# (the published SATNAC configuration) is still reproducible:
#   SAR_ROBOTS=alpha,bravo python3 channel_bridge.py
ROBOTS = [r.strip() for r in
          os.environ.get("SAR_ROBOTS", "alpha,bravo,charlie,delta").split(",")
          if r.strip()]
GROUND_MODEL = {r: f"sar_ground_{r}" for r in ROBOTS}
TARGET_MODELS = {"sar_uav"} | set(GROUND_MODEL.values())

# Keep only the channel models for robots that are actually running.
#
# MODEL_MAP is a fixed four-robot table, and the startup verify loop opens a
# telnet session to EVERY port in it. Under SAR_ROBOTS=alpha,bravo that meant
# dialling charlie (9094) and delta (9095), whose UEs were never launched:
# the probe failed and the bridge exited with
#   FATAL: telnet :9094 never became responsive
# Nothing else notices. The stack comes up, the UEs attach, the patrol logs
# happily — and ploss_dB stays 0.00 on every row forever, so there is no
# pathloss, no terrain and no distance effect at all. A whole run looks
# pristine and teaches nothing. Observed 2026-10-21 on a 2-robot validation:
# 41 cycles, ploss 0.0 dB throughout, RSRP pinned at 51.3 from 43 m to 153 m.
MODEL_MAP = {k: v for k, v in MODEL_MAP.items()
             if any(f"_{r}_" in k for r in ROBOTS)}
if not MODEL_MAP:
    raise SystemExit(f"FATAL: no channel models match SAR_ROBOTS={ROBOTS}")


def pose_cb(msg):
    now = time.time()
    for p in msg.pose:
        name = p.name
        if name not in TARGET_MODELS:
            continue
        pos = (p.position.x, p.position.y, p.position.z)
        positions[name] = pos


def horiz_distance(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1])


def main():
    sys.stdout.reconfigure(line_buffering=True)
    ap = argparse.ArgumentParser()
    ap.add_argument("--dry-run", action="store_true")
    ap.add_argument("--rate", type=float, default=UPDATE_INTERVAL_S)
    ap.add_argument("--ref-distance", type=float, default=REFERENCE_HORIZ_DISTANCE_M)
    ap.add_argument("--no-shadow", action="store_true",
                    help="disable log-normal shadow fading (deterministic "
                         "geometric path loss only, reproducible)")
    # Paired seeds across arms must give the same channel randomness: the
    # 3GPP shadowing (scripts/g3_channel.py) is seeded from SAR_SEED.
    ap.add_argument("--shadow-seed", type=int,
                    default=int(os.environ["SAR_SEED"]) if os.environ.get("SAR_SEED", "").isdigit() else None,
                    help="RNG seed for shadow fading, for reproducible runs")
    args = ap.parse_args()
    if args.shadow_seed is not None:
        random.seed(args.shadow_seed)

    # ONE TelnetLink PER PORT, shared by all models on that port. OAI's
    # telnet server accepts a single client: a second socket to the same
    # port completes the TCP handshake (listen backlog) but is never
    # accepted, and every write to it is silently discarded. With one
    # link per model, bravo's gNB-side UL commands (second socket to
    # 9091) vanished without any error — its uplink channel was never
    # modulated in any campaign before 2026-07-11.
    port_links = {}
    for name, (port, _idx, _base) in MODEL_MAP.items():
        if port not in port_links:
            port_links[port] = TelnetLink(port)
    links = {name: port_links[port] for name, (port, _i, _b) in MODEL_MAP.items()}

    if not args.dry_run:
        for port, link in port_links.items():
            # Probe until LIVE, not merely connected: a connection sitting
            # in the server's accept backlog (e.g. behind a dead client not
            # yet reaped) completes the TCP handshake but drops all writes.
            # Only a connection that answers a query is trustworthy.
            live = False
            for attempt in range(10):
                if link.sock is not None:
                    try:
                        link.sock.close()
                    except OSError:
                        pass
                    link.sock = None
                if link.connect() and "model" in link.query("channelmod show current", wait=1.5):
                    live = True
                    break
                time.sleep(2.5)
            if not live:
                print(f"FATAL: telnet :{port} never became responsive")
                return
            print(f"[verify] telnet :{port}: connection live (attempt {attempt+1})")
        # Read-back verification: write each model's baseline, then parse
        # it back from `channelmod show current`. A silently-dropped write
        # (this bug's signature) fails loudly here instead of poisoning a
        # whole campaign.
        for name, (port, idx, base) in MODEL_MAP.items():
            port_links[port].send(f"channelmod modify {idx} ploss {-base:.2f}")
        time.sleep(1)
        for port, link in port_links.items():
            expect = {idx: -base for n, (p, idx, base) in MODEL_MAP.items() if p == port}
            ok = False
            for attempt in range(8):   # 5 fading models print ~2.5 KB; give slow replies time
                reply = link.query("channelmod show current", wait=3.0)
                # pair model index -> its own block's path loss
                got = {}
                # NOTE: don't split on "model " — the "model owner:" line
                # inside each block would sever the header from its params
                for m in re.finditer(
                        r"model (\d+) rfsimu[\s\S]*?path loss: (-?[\d.]+)",
                        reply):
                    got[int(m.group(1))] = float(m.group(2))
                ok = all(got.get(i) is not None and abs(got[i] - w) < 0.01
                         for i, w in expect.items())
                if ok:
                    break
                # empty/partial replies happen on a freshly-drained
                # connection — resend baselines and retry before declaring
                # the link dead
                for n, (p, idx, base) in MODEL_MAP.items():
                    if p == port:
                        link.send(f"channelmod modify {idx} ploss {-base:.2f}")
                time.sleep(2)
            if not ok:
                print(f"FATAL: telnet :{port} read-back failed after retries "
                      f"(expect {expect}, got {got}) — writes may be dropped")
                return
            print(f"[verify] telnet :{port}: all model baselines read back OK")

    # gz subscription starts AFTER telnet verification — fail fast on a
    # bad RAN link before touching the simulation side.
    gz = GzNode()
    ok = gz.subscribe(Pose_V, POSE_TOPIC, pose_cb)
    if not ok:
        print(f"ERROR: failed to subscribe to {POSE_TOPIC}")
        return
    print(f"Subscribed to {POSE_TOPIC}")

    pl_ref, _, _, _ = a2g_path_loss(args.ref_distance, UAV_DEFAULT_H)

    os.makedirs(os.path.dirname(CSV_PATH), exist_ok=True)
    csv_new = not os.path.exists(CSV_PATH)
    csv_file = open(CSV_PATH, "a", newline="")
    writer = csv.writer(csv_file)
    if csv_new:
        # Header built from ROBOTS in the SAME order the row is assembled
        # below. The previous header was hand-written and had drifted out of
        # sync with the writer — it listed the per-UE fields grouped by field
        # while the rows emit them grouped by UE, so anything loading the file
        # by header silently mis-assigned every column (DATA_AUDIT.md 5.2).
        # Deriving both from one list is what stops that recurring.
        hdr = ["timestamp", "uav_x", "uav_y", "uav_z"]
        for r in ROBOTS:
            hdr += [f"{r}_d_horiz", f"{r}_delta_db"]
        for r in ROBOTS:
            hdr += [f"{r}_speed_ms", f"{r}_ch_type", f"{r}_forgetfact"]
        hdr += list(MODEL_MAP.keys())
        writer.writerow(hdr)

    tick_speed = TickSpeed()
    fade_sent = {}                     # name -> (riceanf, forgetf) last sent
    fade_writer = None
    if CHANNEL_MODE != "awgn":
        fnew = not os.path.exists(FADING_LOG)
        fade_f = open(FADING_LOG, "a", newline="")
        fade_writer = csv.writer(fade_f)
        if fnew:
            fh = ["timestamp", "channel_mode", "regen_us"]
            for name in MODEL_MAP:
                fh += [f"{name}_riceanf", f"{name}_forgetf", f"{name}_fd_hz"]
            fade_writer.writerow(fh)
        print(f"Fading: SAR_CHANNEL={CHANNEL_MODE}, redraw every {REGEN_S * 1e6:.0f} us, "
              f"K_LOS {K_LOS_DB} dB -> logging {FADING_LOG}")

    rt_service = RtService(RT_SITE) if RT_SITE else None

    # 3GPP worlds (sar_g3_*): the user's governing table — TR 38.901 RMa/UMa/
    # UMi + O2I, ITU-R P.526 terrain diffraction, ITU-R P.833 vegetation —
    # with LoS/blockage from the world's own meshes (scripts/g3_channel.py).
    g3 = None
    g3_writer = None
    if WORLD.startswith("sar_g3_"):
        sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "scripts"))
        import logging as _lg
        _lg.disable(_lg.WARNING)
        from g3_channel import G3Channel, FC_GHZ as _G3F
        import channel3gpp as _c3
        g3 = G3Channel(WORLD, seed=args.shadow_seed)
        _sc0 = "UMa" if g3.kind == "urban" else "RMa"
        pl_ref, _ = _c3.scenario_pl(_sc0, args.ref_distance, math.hypot(args.ref_distance, UAV_DEFAULT_H),
                                    UAV_DEFAULT_H, 1.5, _G3F, True)
        g3_path = os.path.expanduser("~/sar_sim/logs/g3_channel_log.csv")
        _new = not os.path.exists(g3_path)
        g3_writer = csv.writer(open(g3_path, "a", newline="", buffering=1))
        if _new:
            g3_writer.writerow(["timestamp", "robot", "scenario", "pl_db", "los", "base_db", "blockers",
                                "diffraction_db", "o2i_db", "canopy_m", "vegetation_db", "shadow_db",
                                "rubble_db", "d3d_m"])
        print(f"3GPP world {WORLD}: {g3.kind}, {len(g3.geom.buildings)} buildings, "
              f"{len(g3.geom.trees)} tree crowns, terrain={'yes' if g3.geom.grid is not None else 'flat'}, "
              f"rooftop p90 {g3.geom.rooftop_m:.1f} m, pl_ref {pl_ref:.1f} dB -> logs/g3_channel_log.csv")
        print(f"Calibration: DL ploss = PL - {PL_CAL_DB:.0f} dB, UL +{UL_OFFSET_DB:.0f} dB, "
              f"no per-robot baselines (docs/UE_RECOVERY_DIAGNOSIS_20261115.md)")

    # CU on the ground, DU on the UAV: F1 over a UAV-to-ground radio whose
    # quality follows the geometry (scripts/midhaul.py; applied by
    # scripts/midhaul_shaper.py). Off unless SAR_MIDHAUL=radio.
    midhaul = None
    if os.environ.get("SAR_MIDHAUL") == "radio":
        sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "scripts"))
        import midhaul as _mh
        from site_ground import Ground as _Ground      # terrain height on site AND 3GPP worlds
        gs_xyz = _mh.gs_position(WORLD, _Ground(WORLD))
        if gs_xyz is None:
            print("FATAL: SAR_MIDHAUL=radio but this site has no ground-station position "
                  "(worlds/sites/<site>/ground_station.json: no road in site)")
            return
        midhaul = _mh.Midhaul(gs_xyz, os.path.expanduser("~/sar_sim/logs/midhaul_log.csv"), fc_hz=FC_HZ)
        print(f"Midhaul: radio to ground station antenna at "
              f"({gs_xyz[0]:.1f}, {gs_xyz[1]:.1f}, {gs_xyz[2]:.1f}) -> logs/midhaul_log.csv")

    # Sync-acquisition assist (scripts/sync_assist.py, 15 Nov): an OAI UE that
    # lost sync re-acquires only at a SINR ~25 dB above what holds the link;
    # while it searches inside holdable coverage, give it a clean channel.
    assist = None
    if os.environ.get("SAR_SYNC_ASSIST", "1") == "1" and not args.dry_run:
        sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "scripts"))
        from sync_assist import SyncAssist, ASSIST_DB, LIMIT_LOS_DB, LIMIT_NLOS_DB
        assist = SyncAssist(ROBOTS, {r: f"/tmp/ue_{r}.log" for r in ROBOTS},
                            os.path.expanduser("~/sar_sim/logs/sync_assist_log.csv"))
        print(f"Sync assist: ON (clean {ASSIST_DB:.0f} dB while a UE searches with mean DL loss <= "
              f"{LIMIT_LOS_DB:.0f} dB LoS / {LIMIT_NLOS_DB:.0f} dB NLoS) -> logs/sync_assist_log.csv")
    dl_mean = {r: None for r in ROBOTS}   # last modelled DL loss per robot (assist eligibility)
    assisted = set()                      # model names currently on the clean channel
    assist_on = {r: False for r in ROBOTS}

    last_sent = {name: base for name, (_p, _i, base) in MODEL_MAP.items()}
    smoothed = {name: base for name, (_p, _i, base) in MODEL_MAP.items()}
    shadow = {name: 0.0 for name in MODEL_MAP}   # AR(1) shadow-fade state
    sent_ds = set()
    prev_accepted = {}

    print(f"Reference: {args.ref_distance:.1f}m horiz -> pl_ref={pl_ref:.1f}dB")
    print("Waiting for pose data..." if not positions else "Pose data flowing.")

    try:
        while True:
            time.sleep(args.rate)

            if "sar_uav" not in positions:
                print("waiting for UAV pose...")
                continue

            uav = positions["sar_uav"]
            uav_h = uav[2] if uav[2] > 0 else UAV_DEFAULT_H
            now = time.time()
            uav_speed = tick_speed("sar_uav", uav, now)

            row = [datetime.now().isoformat(), *uav]

            # Real-terrain site: one ray-tracing query for all robots this cycle.
            rt_rep = None
            if rt_service is not None:
                rx = {GROUND_MODEL[k]: [positions[GROUND_MODEL[k]][0], positions[GROUND_MODEL[k]][1],
                                        positions[GROUND_MODEL[k]][2] + RX_ANTENNA_M]
                      for k in ROBOTS if GROUND_MODEL[k] in positions}
                if midhaul is not None:
                    rx["sar_ground_station"] = list(midhaul.gs)
                try:
                    rt_rep = rt_service.query(uav, rx)
                except Exception as e:
                    print(f"  [rt] query failed ({e}); keeping last ploss this cycle", flush=True)
                    continue

            if midhaul is not None:
                if rt_rep is not None:
                    midhaul.update(uav, rt_gain_db=rt_rep["gain_db"]["sar_ground_station"],
                                   rt_los=rt_rep["los"].get("sar_ground_station"))
                elif g3 is not None:
                    midhaul.update(uav, excess_db=g3.midhaul_excess_db(uav, midhaul.gs, _mh.F_MH_HZ / 1e9))
                else:
                    _blk, _exc = world_channel(uav, midhaul.gs)
                    midhaul.update(uav, excess_db=_exc if _blk is not False else 0.0)

            # Compute per-UE metrics
            ue_data = {}
            for key in ROBOTS:
                ue_name = GROUND_MODEL[key]
                if ue_name not in positions:
                    ue_data[key] = None
                    continue
                ue_pos = positions[ue_name]
                d_horiz = horiz_distance(uav, ue_pos)

                # Glitch filter: reject position jumps > 50m (Gazebo artifact)
                prev_horiz = prev_accepted.get(ue_name)
                if prev_horiz is not None and abs(d_horiz - prev_horiz) > POSITION_MAX_JUMP_M:
                    print(f"  [GLITCH] {ue_name} jumped {abs(d_horiz - prev_horiz):.0f}m — skipping")
                    ue_data[key] = None
                    continue
                prev_accepted[ue_name] = d_horiz

                # Per-world terrain coupling: deterministic LoS block and/or
                # graded excess loss (foliage / diffraction / wall). Open-field
                # returns (None, 0) -> probabilistic elevation-angle model.
                k_db = None
                if g3 is not None:
                    pl, _los, k_db, d_3d, _parts = g3.link(ue_name, uav, ue_pos)
                    los_p = 1.0 if _los else 0.0
                    g3_writer.writerow([datetime.now().isoformat(), key, _parts["scenario"], round(pl, 2),
                                        _parts["los"], _parts["base_db"], _parts["blockers"],
                                        _parts["diffraction_db"], _parts["o2i_db"], _parts["canopy_m"],
                                        _parts["vegetation_db"], _parts["shadow_db"],
                                        os.environ.get("SAR_RUBBLE_DB", "0"), round(d_3d, 1)])
                elif rt_rep is not None:
                    # Ray-traced large-scale loss over the real terrain.
                    pl = -rt_rep["gain_db"][ue_name]
                    los_p = 1.0 if rt_rep["los"].get(ue_name) else 0.0
                    d_3d = math.dist(uav, ue_pos)
                    if SITE_CANOPY_M > 0:
                        depth = canopy_depth(uav, ue_pos)
                        pl += foliage_loss_db(depth)
                        if depth >= DEPTH_NLOS_M:
                            los_p = 0.0            # under deep canopy: no clear LoS
                else:
                    blocked, excess = world_channel(uav, ue_pos)
                    pl, los_p, d_3d, theta = a2g_path_loss(d_horiz, uav_h,
                                                           los_blocked=blocked,
                                                           excess_db=excess)
                delta = pl - pl_ref
                speed = tick_speed(ue_name, ue_pos, now)
                # Log what is APPLIED (see SAR_CHANNEL notes above).
                if CHANNEL_MODE == "awgn":
                    ch_type, forgetfact, riceanf, fd = "AWGN", None, None, None
                else:
                    ch_type = "TDL_A" if CHANNEL_MODE == "tdl" else "FLAT_RAYLEIGH_RICIAN"
                    riceanf, forgetfact, fd = fading_params(los_p, speed + uav_speed, k_db)
                offset = distance_to_offset(d_3d)
                ue_data[key] = {
                    "d_horiz": d_horiz, "delta": delta, "los_p": los_p, "pl": pl,
                    "speed": speed, "ch_type": ch_type,
                    "forgetfact": forgetfact, "offset": offset,
                    "riceanf": riceanf, "fd": fd,
                }

            for key in ROBOTS:
                if ue_data[key]:
                    row += [ue_data[key]["d_horiz"], ue_data[key]["delta"]]
                else:
                    row += ["", ""]

            for key in ROBOTS:
                if ue_data[key]:
                    ff = ue_data[key]["forgetfact"]
                    row += [ue_data[key]["speed"], ue_data[key]["ch_type"],
                            "" if ff is None else f"{ff:.6f}"]
                else:
                    row += ["", "", ""]

            if assist is not None:
                for r in ROBOTS:
                    d_ = ue_data.get(r)
                    assist_on[r] = assist.step(r, dl_mean[r], bool(d_ and d_["los_p"] >= 0.5), now)
                assist.publish()

            # Send telnet commands per model
            for name, (port, idx, baseline) in MODEL_MAP.items():
                ue_key = next((r for r in ROBOTS if r in name), None)
                if ue_key is None:
                    continue
                data = ue_data.get(ue_key)
                if data is None:
                    continue

                # Negative deltas (robot closer than the 50m reference) are
                # allowed: signal is genuinely stronger near the UAV's nadir,
                # floored by PLOSS_MIN. Clamping them to 0 (Jul 3 precaution,
                # alongside the justified MAX_DELTA_DB cap for the 45dB RLF
                # cliff) froze ploss at baseline for ALL distances < 50m —
                # a dead zone that erased channel variation from the ML data.
                capped_delta = min(data["delta"], MAX_DELTA_DB)
                if g3 is not None:            # link-budget calibration, no per-robot baseline
                    raw_ploss = data["pl"] - PL_CAL_DB + (UL_OFFSET_DB if name.endswith("_ul") else 0.0)
                    raw_ploss = max(PLOSS_MIN, min(PLOSS_MAX, raw_ploss))
                else:
                    raw_ploss = max(PLOSS_MIN, min(PLOSS_MAX, baseline + capped_delta))
                smoothed[name] = (EMA_ALPHA * raw_ploss
                                   + (1.0 - EMA_ALPHA) * smoothed[name])

                # Log-normal shadow fading on top of the smoothed mean, with
                # sigma larger under NLoS. Correlated over distance moved
                # (Gudmundson): rho -> 1 when the robot is still, so its
                # shadow offset holds steady instead of flickering; only
                # motion mixes in new fading. Kept separate from the EMA so
                # its stationary std matches sigma rather than being damped.
                if args.no_shadow or rt_service is not None or g3 is not None:
                    # RT: geometry IS the shadowing; 3GPP worlds: 38.901's
                    # correlated shadowing is already inside g3.link()
                    shadow[name] = 0.0
                else:
                    sigma = (SHADOW_SIGMA_NLOS if data["los_p"] < 0.5
                             else SHADOW_SIGMA_LOS)
                    d_moved = max(0.0, data["speed"]) * args.rate
                    rho = math.exp(-d_moved / SHADOW_DCORR_M)
                    shadow[name] = (rho * shadow[name]
                                    + math.sqrt(1.0 - rho ** 2)
                                    * random.gauss(0.0, sigma))
                new_ploss = max(PLOSS_MIN,
                                min(PLOSS_MAX, smoothed[name] + shadow[name]))
                if name.endswith("_dl"):
                    dl_mean[ue_key] = new_ploss

                if assist_on.get(ue_key):
                    if name not in assisted:
                        links[name].send(f"channelmod modify {idx} ploss {-ASSIST_DB:.2f}")
                        links[name].send(f"channelmod modify {idx} riceanf 0.0000")
                        assisted.add(name)
                        last_sent[name] = ASSIST_DB
                        fade_sent.pop(name, None)
                        print(f"  {name}: sync assist ON (modelled {new_ploss:.1f} dB)")
                    continue
                if name in assisted:              # assist over: force the modelled channel back
                    assisted.discard(name)
                    last_sent[name] = -999.0
                    fade_sent.pop(name, None)
                    print(f"  {name}: sync assist OFF (modelled {new_ploss:.1f} dB)")

                if abs(new_ploss - last_sent[name]) >= CHANGE_THRESHOLD_DB:
                    # SIGN NOTE (2026-07-11): OAI's rfsimulator applies this
                    # field as a linear GAIN — apply_channelmod.c: "path_loss_dB
                    # should contain the total path gain"; pow(10, +x/20).
                    # Positive values AMPLIFY (until sample clipping). All
                    # internal math here keeps ploss as a positive attenuation
                    # magnitude; the sign is flipped exactly once, at the wire.
                    if not args.dry_run:
                        links[name].send(f"channelmod modify {idx} ploss {-new_ploss:.2f}")
                    print(f"  {name} (:{port}:{idx}) -> ploss {new_ploss:.2f}dB "
                          f"(d={data['d_horiz']:.1f}m, v={data['speed']:.1f}m/s)")
                    last_sent[name] = new_ploss

                # Set delay offset (runtime-supported)
                if data["offset"] > 0:
                    if not args.dry_run:
                        links[name].send(f"channelmod modify {idx} offset {data['offset']}")

                # Fading (SAR_CHANNEL != awgn): riceanf and forgetf ARE runtime
                # parameters (channelmod_modify_cmd); the model TYPE is not, so
                # LoS/NLoS is expressed through riceanf on one TDL-A link.
                if CHANNEL_MODE != "awgn" and data["riceanf"] is not None:
                    rf, ff = data["riceanf"], data["forgetfact"]
                    prev = fade_sent.get(name)
                    if (prev is None or abs(rf - prev[0]) >= 0.01
                            or abs((1 - ff) - (1 - prev[1])) > 0.1 * max(1e-9, 1 - prev[1])):
                        if not args.dry_run:
                            links[name].send(f"channelmod modify {idx} riceanf {rf:.4f}")
                            links[name].send(f"channelmod modify {idx} forgetf {ff:.8f}")
                        fade_sent[name] = (rf, ff, data["fd"])

            if fade_writer is not None:
                frow = [datetime.now().isoformat(), CHANNEL_MODE, round(REGEN_S * 1e6)]
                for name in MODEL_MAP:
                    v = fade_sent.get(name)
                    frow += ([f"{v[0]:.4f}", f"{v[1]:.8f}", f"{v[2]:.1f}"] if v
                             else ["", "", ""])
                fade_writer.writerow(frow)
                fade_f.flush()

            # Same iteration order as the header's MODEL_MAP tail.
            row.extend(f"{last_sent[k]:.2f}" if k in last_sent else ""
                       for k in MODEL_MAP)
            writer.writerow(row)
            csv_file.flush()

    except KeyboardInterrupt:
        print("\nStopping channel bridge.")
    finally:
        csv_file.close()


if __name__ == "__main__":
    main()
