#!/usr/bin/env python3
"""Export the campaign as analysis-ready CSVs (read-only on the logs).

    python3 scripts/mission/export_data.py [OUT_DIR]      (default ~/Downloads/sar_data_<date>)

Writes:
  runs.csv           one row per finished v3 run (all arms, valid or not)
  robot_seconds.csv  one row per robot per second of every finished v3 run
  README.md          what every column means
Only runs that reached >= 90 % of their planned length are exported; runs in
flight are skipped. Excluded runs are KEPT and flagged (valid=0, reason).
"""
import glob
import json
import os
import sys
from datetime import datetime
from pathlib import Path

import numpy as np
import pandas as pd

REPO = Path(__file__).resolve().parents[2]
R = ["alpha", "bravo", "charlie", "delta"]
TZ_LOCAL = "Africa/Johannesburg"          # channel logs are local time, mission logs UTC
ARM = {"hover": "B0", "centroid": "B1", "ai": "AI", "ai_offline": "AI-offline", "ai_online": "AI-online",
       "oracle": "Oracle", "explore": "Explore"}
KPI = {"c2_dl_deliv_pct": "c2_delivery_pct", "c2_dl_p95_ms": "c2_p95_ms", "c2_p50_ms": "c2_rtt_p50_ms",
       "telem_aoi_ms": "telemetry_aoi_ms", "lidar_deliv_pct": "lidar_delivery_pct",
       "thermal_deliv_pct": "thermal_delivery_pct", "vid_mbps": "video_mbps",
       "vid_frames_pct": "video_frames_pct", "vid_latency_ms": "video_latency_ms",
       "mac_in_sync": "in_sync", "mac_ul_snr_db": "ul_snr_db", "mac_ul_mcs": "ul_mcs",
       "mac_ul_bler": "ul_bler", "mac_dl_mcs": "dl_mcs", "mac_dl_bler": "dl_bler", "mac_cqi": "cqi",
       "duty_ready": "ready"}


def excluded():
    out, reason = {}, ""
    for l in open(REPO / "scripts/mission/excluded_runs.txt"):
        l = l.strip()
        if l.startswith("#"):
            reason = l.lstrip("# ").strip() if not reason or "Reason" in l or ":" in l[:20] else reason + " " + l.lstrip("# ")
        elif l:
            out[l] = reason[:200]
        else:
            reason = ""
    return out


def longest(b):
    best = cur = 0
    for v in b:
        cur = cur + 1 if v else 0
        best = max(best, cur)
    return best


def g3_log(stack):
    g = pd.read_csv(REPO / f"logs/stacks/{stack}/g3_channel_log.csv", low_memory=False)
    g["ts"] = pd.to_datetime(g.timestamp, errors="coerce", format="ISO8601").dt.tz_localize(
        TZ_LOCAL, ambiguous="NaT").dt.tz_convert(None)
    return g.dropna(subset=["ts"])


def main():
    out = Path(sys.argv[1]) if len(sys.argv) > 1 else Path.home() / "Downloads" / f"sar_data_{datetime.now():%Y%m%d_%H%M}"
    out.mkdir(parents=True, exist_ok=True)
    excl = excluded()
    runs, secs = [], []
    for stack in ("s1", "s2"):
        g3 = g3_log(stack)
        for js in sorted(glob.glob(str(REPO / f"logs/stacks/{stack}/mission_g3_*_v3_*.json"))):
            meta = json.load(open(js))
            rid = meta["run_id"]
            m = pd.read_csv(js[:-5] + ".csv", low_memory=False)
            if len(m) < 0.9 * meta.get("duration_s", 1200):
                continue                                       # in flight or aborted
            m = m[m.t_s >= meta.get("warmup_s", 20)].reset_index(drop=True)
            ts = pd.to_datetime(m.timestamp, format="ISO8601").dt.tz_convert(None)
            cond = rid.split("_")[1]
            arm = ARM.get(meta["policy"], meta["policy"])
            short = meta["duration_s"] < 1200
            valid = int(rid not in excl and not short)
            reason = excl.get(rid, "short test/smoke run" if short else "")
            rd = pd.concat([m[f"{r}_duty_ready"].fillna(0).astype(bool) for r in R], axis=1)
            row = dict(run_id=rid, stack=stack, condition=cond, arm=arm, policy=meta["policy"],
                       seed=meta["seed"], world=meta["world"], mission=meta["mission"],
                       rubble_db=meta.get("rubble_db"), duration_s=meta["duration_s"],
                       started_utc=meta.get("started_utc"), valid=valid, excluded_reason=reason,
                       seconds_analysed=len(m),
                       all4_ready_pct=100 * rd.all(axis=1).mean(),
                       ge3_ready_pct=100 * (rd.sum(axis=1) >= 3).mean(),
                       worst_robot_ready_pct=100 * rd.mean().min(),
                       best_robot_ready_pct=100 * rd.mean().max(),
                       longest_outage_any_robot_s=max(longest(~rd[c]) for c in rd))
            for i, r in enumerate(R):
                row[f"{r}_ready_pct"] = 100 * rd.iloc[:, i].mean()
                row[f"{r}_longest_outage_s"] = longest(~rd.iloc[:, i])
            row.update(uav_flown_m=float(np.hypot(np.diff(m.uav_x), np.diff(m.uav_y)).sum() + np.abs(np.diff(m.uav_z)).sum()),
                       uav_agl_median_m=m.uav_agl.median(), uav_agl_max_m=m.uav_agl.max(),
                       uav_max_from_home_m=float(np.hypot(m.uav_x, m.uav_y).max()),
                       uav_grounded_pct=100 * (m.uav_agl < 5).mean(),
                       midhaul_up_pct=100 * m.mh_up.mean(), midhaul_snr_min_db=m.mh_snr_db.min(),
                       midhaul_snr_median_db=m.mh_snr_db.median())
            runs.append(row)
            # per robot-second
            for r in R:
                x = g3[g3.robot == r].set_index("ts").sort_index()
                x = x[(x.index >= ts.min() - pd.Timedelta("5s")) & (x.index <= ts.max() + pd.Timedelta("5s"))]
                near = lambda col: x[col].reindex(ts, method="nearest", tolerance=pd.Timedelta("5s")).values if len(x) else np.nan
                d = pd.DataFrame({"run_id": rid, "condition": cond, "arm": arm, "seed": meta["seed"],
                                  "valid": valid, "t_s": m.t_s.values, "robot": r,
                                  "robot_x": m[f"{r}_x"].values, "robot_y": m[f"{r}_y"].values, "robot_z": m[f"{r}_z"].values,
                                  "uav_x": m.uav_x.values, "uav_y": m.uav_y.values, "uav_z": m.uav_z.values,
                                  "uav_agl": m.uav_agl.values,
                                  "dist_2d_m": np.hypot(m[f"{r}_x"] - m.uav_x, m[f"{r}_y"] - m.uav_y).values,
                                  "midhaul_up": m.mh_up.values, "midhaul_snr_db": m.mh_snr_db.values})
                for src, dst in KPI.items():
                    d[dst] = m[f"{r}_{src}"].values if f"{r}_{src}" in m else np.nan
                d["path_loss_db"] = near("pl_db")
                d["los"] = near("los")
                d["modelled_ul_loss_db"] = np.clip(d.path_loss_db - 91.0, 0, 45)
                secs.append(d)
    runs = pd.DataFrame(runs).sort_values(["arm", "condition", "seed"])
    runs.round(3).to_csv(out / "runs.csv", index=False)
    pd.concat(secs).round(3).to_csv(out / "robot_seconds.csv", index=False)
    (out / "README.md").write_text(README.format(n=len(runs), v=int(runs.valid.sum()),
                                                 when=f"{datetime.now():%Y-%m-%d %H:%M}"))
    print(out, len(runs), "runs,", int(runs.valid.sum()), "valid")


README = """# SAR UAV-5G campaign data (v3), exported {when}

{n} finished runs ({v} valid). Source: logs/stacks/s1|s2 (raw logs), via
scripts/mission/export_data.py. Re-run that script to refresh.

Filter on `valid == 1` for analysis. Runs with valid = 0 are kept for
transparency; `excluded_reason` says why (platform fault, superseded model,
short test run). Arms: B0 = hover at 40 m over launch, B1 = follow the robots'
centroid at 40 m, Explore = random positions (AI training data, never
evaluated), Oracle = upper bound that knows the map, AI = learned placement.
Seeds are PAIRED across B0/B1/AI/Oracle: same seed = same robot paths.
The first 20 s of every run (warm-up) are already removed.

## runs.csv (one row per run)
run_id, stack, condition (rural, hilly, urban, damaged0/10/20/30 = rubble dB,
forest), arm, policy, seed, world, mission, rubble_db, duration_s, started_utc,
valid, excluded_reason, seconds_analysed.
all4_ready_pct: % of seconds all four robots duty-ready (the paper's R_all).
ge3_ready_pct: % of seconds at least 3 of 4 ready.
worst/best_robot_ready_pct: the lowest/highest robot's ready %.
longest_outage_any_robot_s: longest continuous not-ready spell of any robot.
<robot>_ready_pct, <robot>_longest_outage_s: per robot (alpha..delta).
uav_flown_m (path length incl. station-keeping in wind), uav_agl_median/max_m
(height above ground), uav_max_from_home_m, uav_grounded_pct (AGL < 5 m),
midhaul_up_pct, midhaul_snr_min/median_db.

## robot_seconds.csv (one row per robot per second)
run_id, condition, arm, seed, valid, t_s (mission time, s), robot.
Positions (m, world frame): robot_x/y/z, uav_x/y/z, uav_agl, dist_2d_m.
midhaul_up (1/0), midhaul_snr_db.
ready: duty-ready this second (1/0), default thresholds:
  C2 one-way delivery >= 99.9 % over a 10 s window and p95 delay <= 50 ms,
  telemetry age <= 1 s, LiDAR and thermal delivery >= 95 %,
  video >= 0.48 Mb/s with >= 95 % of frames delivered.
c2_delivery_pct, c2_p95_ms (one-way downlink, 10 s window), c2_rtt_p50_ms,
telemetry_aoi_ms, lidar_delivery_pct, thermal_delivery_pct, video_mbps,
video_frames_pct, video_latency_ms (per-second mean).
Radio (from the DU's MAC): in_sync, ul_snr_db, ul_mcs, ul_bler, dl_mcs,
dl_bler, cqi. Empty = no report that second.
Channel model (analysis only; never an input to the AI): path_loss_db
(TR 38.901 + ITU-R, incl. shadowing), los (1/0), modelled_ul_loss_db =
clamp(path_loss_db - 91, 0, 45), the uplink loss the emulator is driven with.
"""

if __name__ == "__main__":
    main()
