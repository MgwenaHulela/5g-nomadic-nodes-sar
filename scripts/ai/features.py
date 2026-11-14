"""Terrain-blind features for the placement AI (one definition for training
and for live decisions, so they cannot drift apart).

Allowed inputs (design doc, section 3): GPS positions of the UAV, the robots
and the ground kit; each robot's measured radio KPIs (DU MAC: UL SNR, BLER,
MCS, CQI) and service KPIs (C2 delivery and delay, telemetry age of
information, video rate); the midhaul's measured SNR.
NEVER: path loss, LoS flags, building/terrain geometry, the world name, or
anything from the simulator's channel log. FORBIDDEN is checked below.

A sample describes one robot at time t (UAV at its CURRENT position) and a
CANDIDATE UAV position; the label (training) is whether that robot is
duty-ready HORIZON_S later, when the UAV is at the candidate position.
"""
import math

FORBIDDEN = ("ploss", "rsrp_computed", "los", "terrain", "world", "building", "o2i",
             "diffraction", "vegetation", "canopy", "shadow")
HORIZON_S = 20.0
F_MH_HZ = 5.8e9


def geom(uav, rob):
    dx, dy, dz = uav[0] - rob[0], uav[1] - rob[1], uav[2] - rob[2]
    d2 = math.hypot(dx, dy)
    return d2, math.hypot(d2, dz), math.degrees(math.atan2(dz, max(d2, 1.0)))


def fspl(d, f=F_MH_HZ):
    return 20 * math.log10(max(d, 1.0)) + 20 * math.log10(f) - 147.55


def robot_features(cur_uav, cand_uav, rob, kpi):
    """kpi: the robot's recent measured KPIs (dict; missing values -> -1)."""
    d2c, d3c, elc = geom(cur_uav, rob)
    d2n, d3n, eln = geom(cand_uav, rob)

    def k(name, default=-1.0):
        v = kpi.get(name)
        return default if v is None or v == "" else float(v)
    f = {
        "d2_cur": d2c, "d3_cur": d3c, "elev_cur": elc,
        "d2_cand": d2n, "d3_cand": d3n, "elev_cand": eln,
        "d3_ratio_db": 20 * math.log10(max(d3n, 1.0) / max(d3c, 1.0)),   # free-space change if moved
        "delev": eln - elc,
        "move_m": math.dist(cur_uav, cand_uav),
        "cand_h_above_robot": cand_uav[2] - rob[2],
        "ul_snr_db": k("mac_ul_snr_db"), "ul_bler": k("mac_ul_bler"), "ul_mcs": k("mac_ul_mcs"),
        "cqi": k("mac_cqi"), "ph_db": k("mac_ph_db"), "ul_retx": k("mac_ul_retx_share"),
        "c2_deliv": k("c2_deliv_pct"), "c2_p95": k("c2_p95_ms", 2000.0),
        "c2_dl_p95": k("c2_dl_p95_ms", 2000.0), "aoi_ms": k("telem_aoi_ms", 60000.0),
        "vid_mbps": k("vid_mbps"), "ready_now": k("duty_ready", 0.0),
    }
    for name in f:
        assert not any(b in name for b in FORBIDDEN), f"forbidden feature {name}"
    return f


def midhaul_features(cur_uav, cand_uav, gs, mh_snr_now):
    """Midhaul feasibility, terrain-blind: free-space change from the current
    to the candidate distance, anchored on the MEASURED current SNR."""
    if gs is None or mh_snr_now in (None, ""):
        return None
    dc, dn = math.dist(cur_uav, gs), math.dist(cand_uav, gs)
    return float(mh_snr_now) - (fspl(dn) - fspl(dc))
