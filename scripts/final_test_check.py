#!/usr/bin/env python3
"""Per-upgrade health check of the 14 Nov final test (run_final_test.sh).

For every run listed in the two f1_sweep_*_runs.csv files it reports, from the
run's own logs only (nothing imputed; runs with < 50 rows are listed, not used):

  U1 CU/DU   layout running, radio-thread pin, F1 delay set; C2 RTT (min of the
             per-cycle echo RTT) should rise by about 2x the one-way F1 delay
  U2 video   adaptive MOBDrone goodput, frame delivery, latency
  U3 fading  channel_fading_log rows inside the run window (flat mode, Rician
             factor and forgetting factor actually being set)
  U4 PX4     telemetry: altitude hold, horizontal wander, battery, swaps, mode
  U5 terrain ploss spread (0 everywhere = channel bridge not applying loss),
             robot path length; Sionna RT / kinematic are site runs only
  sensors    delivery and latency per stream
  outcome    C2 up (loss < 50 %), all-4-up, time-weighted as in
             scripts/ml/final_repeats_interim.py

    python3 scripts/final_test_check.py        # -> logs/final_test_check.csv
"""
import glob
import json
from pathlib import Path

import numpy as np
import pandas as pd

REPO = Path(__file__).resolve().parents[1]
L = REPO / "logs"
SWEEPS = ["f1_sweep_20261114_052156_runs.csv", "f1_sweep_20261114_080526_runs.csv"]


def tw(dt, x):
    m = ~np.isnan(x)
    return float(np.sum(dt[m] * x[m]) / dt[m].sum()) if m.any() else np.nan


fad = pd.read_csv(L / "channel_fading_log.csv", low_memory=False)
fad["t"] = pd.to_datetime(fad.timestamp, errors="coerce").dt.tz_localize("Africa/Johannesburg",
                                                                          ambiguous="NaT").dt.tz_convert("UTC")
rows = []
for sw in SWEEPS:
    for r in pd.read_csv(L / sw).itertuples():
        out = dict(world=r.world.replace("sar_", "").replace("site_", ""), layout=r.layout,
                   f1_ms=r.f1_delay_ms, dir=r.campaign_dir, checks=r.checks)
        f = REPO / r.campaign_dir / f"{r.world}.csv"
        d = pd.read_csv(f, low_memory=False) if f.exists() else None
        if d is None or len(d) < 50:
            out["status"] = "NO DATA"; rows.append(out); continue
        out["status"] = "ok"
        rid = d.run_id.iloc[0]
        t = pd.to_datetime(d.timestamp, utc=True)
        ts = (t - t.iloc[0]).dt.total_seconds().values
        dt = np.clip(np.diff(ts, append=ts[-1] + np.median(np.diff(ts))), 0, 120)
        out["minutes"] = round(ts[-1] / 60, 1)
        # U1
        sj = json.load(open(L / f"setup_{rid}.json"))
        out["U1_layout"] = sj["gnb_layout_running"]
        out["U1_pin"] = sj["radio_thread_cpu_affinity"]
        out["U1_f1_set"] = sj["f1_delay_ms_one_way"]
        rtt = np.concatenate([d[f"{c}_c2_rtt_ms"].values for c in "abcd"]).astype(float)
        out["c2_rtt_p10_ms"] = round(np.nanpercentile(rtt, 10), 1)
        out["c2_rtt_med_ms"] = round(np.nanmedian(rtt), 1)
        # U2
        g = np.column_stack([d[f"{c}_vid_goodput_mbps"].values for c in "abcd"]).astype(float)
        fr = np.column_stack([d[f"{c}_vid_frame_delivery_pct"].values for c in "abcd"]).astype(float)
        lat = np.column_stack([d[f"{c}_vid_latency_ms"].values for c in "abcd"]).astype(float)
        out["U2_vid_mbps_per_robot"] = round(np.nanmean(g), 2)
        out["U2_frames_pct"] = round(np.nanmean(fr), 1)
        out["U2_vid_lat_med_ms"] = round(np.nanmedian(lat), 0)
        out["U2_vid_rows_nan_pct"] = round(100 * np.isnan(g).mean(), 1)
        # U3
        w = fad[(fad.t >= t.iloc[0]) & (fad.t <= t.iloc[-1])]
        out["U3_fading_rows"] = len(w)
        out["U3_mode"] = ",".join(sorted(w.channel_mode.dropna().astype(str).unique()))
        kcols = [c for c in w.columns if c.endswith("_riceanf")]
        out["U3_riceanf_range"] = (f"{w[kcols].min().min():.3f}-{w[kcols].max().max():.3f}"
                                   if len(w) else "")
        # U4
        px = pd.read_csv(L / f"px4_telemetry_{rid}.csv")
        air = px[px.in_air == 1]
        out["U4_z_mean"] = round(air.z_m.mean(), 1)
        out["U4_z_sd"] = round(air.z_m.std(), 2)
        out["U4_xy_wander_p95_m"] = round(np.percentile(np.hypot(air.x_m, air.y_m), 95), 2)
        out["U4_batt_end"] = px.battery_pct.iloc[-1]
        out["U4_swaps"] = int(px.swaps.max())
        out["U4_offboard_pct"] = round(100 * (px.flight_mode == "OFFBOARD").mean(), 1)
        # U5
        pl = np.column_stack([d[f"{c}_ploss_dB"].values for c in "abcd"]).astype(float)
        out["U5_ploss_mean"] = round(np.nanmean(pl), 1)
        out["U5_ploss_max"] = round(np.nanmax(pl), 1)
        out["U5_ploss_zero_pct"] = round(100 * (pl == 0).mean(), 1)
        path = [np.nansum(np.hypot(np.diff(d[f"{c}x_m"]), np.diff(d[f"{c}y_m"]))) for c in "abcd"]
        out["U5_path_m_min"] = round(min(path)); out["U5_path_m_max"] = round(max(path))
        # sensors
        for s in ["telemetry", "lidar", "thermal"]:
            sv = pd.concat([pd.read_csv(p) for p in glob.glob(str(L / f"sensors_{rid}_*.csv"))])
            sv = sv[sv.stream == s]
            out[f"S_{s}_deliv_pct"] = round(100 * sv.delivered.sum() / max(sv.sent.sum(), 1), 1)
            out[f"S_{s}_lat_med_ms"] = round(sv.latency_ms.median(), 0)
        # outcome
        up = np.column_stack([d[f"{c}_c2_loss_pct"].values for c in "abcd"]).astype(float) < 50
        n = up.sum(1)
        out["c2_up_pct"] = round(100 * np.sum(dt * up.mean(1)) / dt.sum(), 1)
        out["all4_up_pct"] = round(100 * np.sum(dt * (n == 4)) / dt.sum(), 1)
        rows.append(out)

df = pd.DataFrame(rows)
df.to_csv(L / "final_test_check.csv", index=False)
pd.set_option("display.width", 250, "display.max_columns", 60)
for grp in [["world", "layout", "f1_ms", "status", "minutes", "c2_up_pct", "all4_up_pct"],
            ["world", "layout", "f1_ms", "U1_layout", "U1_pin", "U1_f1_set", "c2_rtt_p10_ms", "c2_rtt_med_ms"],
            ["world", "layout", "f1_ms", "U2_vid_mbps_per_robot", "U2_frames_pct", "U2_vid_lat_med_ms",
             "U2_vid_rows_nan_pct"],
            ["world", "layout", "f1_ms", "U3_fading_rows", "U3_mode", "U3_riceanf_range"],
            ["world", "layout", "f1_ms", "U4_z_mean", "U4_z_sd", "U4_xy_wander_p95_m", "U4_batt_end",
             "U4_swaps", "U4_offboard_pct"],
            ["world", "layout", "f1_ms", "U5_ploss_mean", "U5_ploss_max", "U5_ploss_zero_pct",
             "U5_path_m_min", "U5_path_m_max"],
            ["world", "layout", "f1_ms"] + [c for c in df.columns if c.startswith("S_")]]:
    print(df[[c for c in grp if c in df.columns]].to_string(index=False), "\n")
