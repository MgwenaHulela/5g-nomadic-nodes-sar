#!/usr/bin/env python3
"""Traditional 5G/network metrics for the journal campaign j1 (30 Nov 2026). Read-only on the logs.

Uses the valid runs of journal_analyse.py (verdict OK, not excluded, UAV loop alive)
and averages each run's per-second mission log over the scored seconds (after warm-up).
Radio values (RSRP, SNR, CQI, MCS, BLER) are averaged over the seconds the robot was
connected; connected_pct gives the coverage. Outputs (paper/journal/results/):
journal_traditional_per_robot.csv, journal_traditional_per_run.csv, journal_traditional_summary.csv
"""
import json
from pathlib import Path
import numpy as np
import pandas as pd

REPO = Path(__file__).resolve().parents[2]
OUT = REPO / "paper/journal/results"
ROB = ["alpha", "bravo", "charlie", "delta"]
MEAN = {"mac_rsrp_dbm": "rsrp_dbm", "mac_ul_snr_db": "ul_snr_db", "mac_cqi": "cqi",
        "mac_dl_mcs": "dl_mcs", "mac_ul_mcs": "ul_mcs", "mac_dl_bler": "dl_bler", "mac_ul_bler": "ul_bler",
        "mac_dl_goodput_mbps": "dl_throughput_mbps", "mac_ul_goodput_mbps": "ul_throughput_mbps",
        "mac_ul_nprb": "ul_prb", "c2_deliv_pct": "c2_delivery_pct", "c2_p50_ms": "c2_latency_p50_ms",
        "c2_p95_ms": "c2_latency_p95_ms", "c2_p99_ms": "c2_latency_p99_ms",
        "vid_mbps": "video_throughput_mbps", "vid_frames_pct": "video_frames_delivered_pct",
        "vid_latency_ms": "video_latency_ms", "telem_deliv_pct": "telemetry_delivery_pct",
        "telem_aoi_ms": "telemetry_age_of_info_ms"}


def main():
    P = pd.read_csv(OUT / "journal_per_run.csv")
    P = P[(P.verdict == "OK") & ~P.excluded & ~P.uav_crash]
    rob_rows, run_rows = [], []
    for _, r in P.iterrows():
        js = next((REPO / "logs/stacks").glob(f"s*/mission_{r.run_id}.json"))
        meta = json.loads(js.read_text())
        m = pd.read_csv(js.with_suffix(".csv"), low_memory=False)
        m = m[m.t_s >= meta.get("warmup_s", 20)].reset_index(drop=True)
        base = dict(run_id=r.run_id, condition=r.cond, policy=r.pol, seed=int(r.seed),
                    readiness_all_pct=r.duty_all_pct)
        per = []
        for rb in ROB:
            x = dict(base, robot=rb, connected_pct=100 * (pd.to_numeric(m[f"{rb}_mac_in_sync"], errors="coerce") == 1).mean())
            for k, v in MEAN.items():
                c = f"{rb}_{k}"
                x[v] = pd.to_numeric(m[c], errors="coerce").mean() if c in m else np.nan
            x["c2_packet_loss_pct"] = 100 - x["c2_delivery_pct"]
            per.append(x)
        rob_rows += per
        D = pd.DataFrame(per)
        u = dict(base)
        for c in D.columns:
            if c not in base and c != "robot":
                u[c] = D[c].mean()
        for k in ("dl_throughput_mbps", "ul_throughput_mbps", "video_throughput_mbps"):
            u[k.replace("_mbps", "_total_mbps")] = D[k].sum()
        u["midhaul_up_pct"] = 100 * (pd.to_numeric(m.mh_up, errors="coerce") == 1).mean()
        u["midhaul_snr_db"] = pd.to_numeric(m.mh_snr_db, errors="coerce").mean()
        u["midhaul_below_18db_s"] = int((pd.to_numeric(m.mh_snr_db, errors="coerce") < 18).sum())
        u["midhaul_rate_mbps"] = pd.to_numeric(m.mh_rate_mbit, errors="coerce").mean()
        u["uav_altitude_agl_m"] = pd.to_numeric(m.uav_agl, errors="coerce").mean()
        u["uav_distance_flown_m"] = float(np.hypot(m.uav_x.diff(), m.uav_y.diff()).sum())
        run_rows.append(u)
    R, U = pd.DataFrame(rob_rows).round(2), pd.DataFrame(run_rows).round(2)
    R.to_csv(OUT / "journal_traditional_per_robot.csv", index=False)
    U.to_csv(OUT / "journal_traditional_per_run.csv", index=False)
    num = [c for c in U.columns if c not in ("run_id", "condition", "policy", "seed")]
    S = U.groupby(["condition", "policy"])[num].mean().round(2).reset_index()
    S.insert(2, "n_runs", U.groupby(["condition", "policy"]).size().values)
    S.to_csv(OUT / "journal_traditional_summary.csv", index=False)
    print(len(R), "robot rows,", len(U), "runs,", len(S), "summary rows")


if __name__ == "__main__":
    main()
