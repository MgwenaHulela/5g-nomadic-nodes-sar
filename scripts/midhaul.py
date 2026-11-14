"""UAV-to-ground midhaul radio for the CU/DU split (SAR_MIDHAUL=radio).

Physical layout: the DU (with the radio unit) flies on the UAV; the CU and
the 5G core are a PORTABLE ground station (GS) the rescue team carries in
and sets up where its tripod antenna sees the UAV (worlds/sites/
ground_station.py; open field: SAR_GS_XY, default 150 m from home). F1-C, F1-U and the drone's MAVLink cross a
point-to-point radio between the UAV and the GS's mast. This module turns the
geometry into what that radio delivers, every bridge tick:

  path gain  sites: Sionna RT gain UAV -> GS antenna at the stack carrier,
             scaled to the midhaul carrier by free-space frequency scaling
             (-20 log10(f_mh / f_c)); other worlds: free space, plus the
             world's own excess loss when it blocks the ray
  SNR        P_tx + G_uav + G_gs + gain - (-174 + 10 log10 B + NF)
  PHY rate   highest MCS whose SNR threshold is met (IEEE 802.11ac VHT,
             40 MHz, 2 spatial streams, long GI), x MAC efficiency
  loss       0 above the MCS0 threshold + LOSS_RAMP_DB; rises linearly to
             100 % at MCS0 threshold - LOSS_RAMP_DB (link down: F1 SCTP then
             times out and the DU drops, as a real cell would)
  delay      radio latency + propagation (d / c)

The result is written atomically to /tmp/sar_midhaul.json, applied to the
F1/MAVLink netem band by scripts/midhaul_shaper.py (root), and logged to
logs/midhaul_log.csv. One netem band carries both directions, so the rate is
shared like a real half-duplex (TDD/CSMA) radio.

All radio parameters are ASSUMPTIONS for a generic licence-exempt 5.8 GHz
drone data link, not a measured product. Each is overridable by env and is
recorded in the run's setup file. [VERIFY] before quoting any in the paper.
"""
import csv
import json
import math
import os
from datetime import datetime

C = 299_792_458.0
ENV = os.environ.get

F_MH_HZ = float(ENV("SAR_MH_FREQ_HZ", "5.8e9"))        # [VERIFY] 5.725-5.875 GHz ISM
BW_HZ = float(ENV("SAR_MH_BW_HZ", "40e6"))              # [VERIFY]
P_TX_DBM = float(ENV("SAR_MH_PTX_DBM", "20"))           # per side [VERIFY] (EIRP <= local limit)
G_UAV_DBI = float(ENV("SAR_MH_G_UAV_DBI", "3"))         # omni on the airframe [VERIFY]
G_GS_DBI = float(ENV("SAR_MH_G_GS_DBI", "14"))          # tracking panel on the mast [VERIFY]
NF_DB = float(ENV("SAR_MH_NF_DB", "7"))                 # [VERIFY]
MAST_M = float(ENV("SAR_MH_MAST_M", "3"))               # portable tripod mast [VERIFY]
LATENCY_MS = float(ENV("SAR_MH_LATENCY_MS", "2.0"))     # radio one-way latency [VERIFY]
MAC_EFF = float(ENV("SAR_MH_MAC_EFF", "0.65"))          # PHY -> MAC throughput [VERIFY]
LOSS_RAMP_DB = 2.0
# 802.11ac VHT, 40 MHz, 2 SS, 800 ns GI: (min SNR dB [VERIFY], PHY Mb/s)
MCS = [(5, 27.0), (8, 54.0), (11, 81.0), (14, 108.0), (17, 162.0),
       (21, 216.0), (23, 243.0), (25, 270.0), (29, 324.0), (31, 360.0)]

STATE_PATH = "/tmp/sar_midhaul.json"


def params():
    return {"freq_hz": F_MH_HZ, "bw_hz": BW_HZ, "ptx_dbm": P_TX_DBM, "g_uav_dbi": G_UAV_DBI,
            "g_gs_dbi": G_GS_DBI, "nf_db": NF_DB, "mast_m": MAST_M, "latency_ms": LATENCY_MS,
            "mac_eff": MAC_EFF, "mcs_table": "802.11ac VHT40 2SS LGI", "assumptions": "[VERIFY]"}


def fspl_db(d_m, f_hz):
    return 20 * math.log10(max(d_m, 1.0)) + 20 * math.log10(f_hz) - 147.55


def link(d3d_m, gain_db_at_fmh):
    """Radio outcome for a given 3D distance and path gain at the midhaul carrier."""
    noise = -174.0 + 10 * math.log10(BW_HZ) + NF_DB
    snr = P_TX_DBM + G_UAV_DBI + G_GS_DBI + gain_db_at_fmh - noise
    phy = 0.0
    mcs = -1
    for i, (thr, rate) in enumerate(MCS):
        if snr >= thr:
            phy, mcs = rate, i
    thr0 = MCS[0][0]
    loss = min(100.0, max(0.0, (thr0 + LOSS_RAMP_DB - snr) / (2 * LOSS_RAMP_DB) * 100.0))
    rate = max(phy, MCS[0][1]) * MAC_EFF          # in the loss ramp: MCS0 with losses
    delay = LATENCY_MS + d3d_m / C * 1e3
    return {"snr_db": round(snr, 2), "mcs": mcs, "phy_mbps": phy, "rate_mbit": round(rate, 2),
            "loss_pct": round(loss, 2), "delay_ms": round(delay, 4), "up": loss < 100.0}


class Midhaul:
    def __init__(self, gs_xyz, log_path, fc_hz=None):
        self.gs = gs_xyz                       # GS antenna position (x, y, z) in world frame
        self.fc = fc_hz
        new = not os.path.exists(log_path)
        os.makedirs(os.path.dirname(log_path), exist_ok=True)
        self.f = open(log_path, "a", newline="")
        self.w = csv.writer(self.f)
        if new:
            self.w.writerow(["timestamp", "uav_x", "uav_y", "uav_z", "d3d_m", "gain_db", "los",
                             "snr_db", "mcs", "phy_mbps", "rate_mbit", "loss_pct", "delay_ms", "up"])

    def update(self, uav, rt_gain_db=None, rt_los=None, excess_db=0.0):
        d3d = math.dist(uav, self.gs)
        if rt_gain_db is not None:
            gain = rt_gain_db - 20 * math.log10(F_MH_HZ / self.fc)
            los = bool(rt_los)
        else:
            gain = -fspl_db(d3d, F_MH_HZ) - excess_db
            los = excess_db <= 0.0
        out = link(d3d, gain)
        out.update({"d3d_m": round(d3d, 1), "gain_db": round(gain, 2), "los": los,
                    "t": datetime.now().isoformat()})
        tmp = STATE_PATH + ".tmp"
        with open(tmp, "w") as fh:
            json.dump(out, fh)
        os.replace(tmp, STATE_PATH)
        self.w.writerow([out["t"], *[round(v, 2) for v in uav], out["d3d_m"], out["gain_db"],
                         int(los), out["snr_db"], out["mcs"], out["phy_mbps"], out["rate_mbit"],
                         out["loss_pct"], out["delay_ms"], int(out["up"])])
        self.f.flush()
        return out


def gs_position(world, ground=None):
    """GS antenna (x, y, z) for a world, or None when the site has no road."""
    here = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    if ENV("SAR_GS_XY"):
        x, y = (float(v) for v in ENV("SAR_GS_XY").split(","))
    elif world.startswith("sar_g3_"):
        p = os.path.join(here, "worlds/g3", world[len("sar_g3_"):], "world_meta.json")
        gs = json.load(open(p)).get("ground_station")
        if not gs:
            return None
        x, y = gs["x"], gs["y"]
    elif world.startswith("sar_site_"):
        p = os.path.join(here, "worlds/sites", world[len("sar_site_"):], "ground_station.json")
        gs = json.load(open(p))
        if "x" not in gs:
            return None
        x, y = gs["x"], gs["y"]
    else:
        x, y = -150.0, 0.0       # open field and other synthetic worlds [VERIFY: staging distance]
    z = ground(x, y) if ground else 0.0
    return (x, y, z + MAST_M)
