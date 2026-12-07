#!/usr/bin/env python3
"""Which duty requirement fails in not-ready robot-seconds, B0/B1 valid runs (18 Nov 2026). Read-only.
Input : ~/Downloads/sar_results_final_20261117/robot_seconds.csv (export_data.py)
Output: paper/v2/figs/baseline_causes.txt
Thresholds = default duty-readiness (paper Table II); recomputed readiness is checked against the logged flag."""
from pathlib import Path
import pandas as pd
SEC = Path.home() / "Downloads/sar_results_final_20261117/robot_seconds.csv"
OUT = Path(__file__).resolve().parent / "baseline_causes.txt"
use = ["condition", "arm", "valid", "c2_delivery_pct", "c2_p95_ms", "telemetry_aoi_ms", "lidar_delivery_pct",
       "thermal_delivery_pct", "video_mbps", "video_frames_pct", "ready"]
P = []
for ch in pd.read_csv(SEC, usecols=use, chunksize=2_000_000):
    ch = ch[(ch.valid == 1) & ch.arm.isin(["B0", "B1"])]
    P.append(pd.DataFrame({"cond": ch.condition, "arm": ch.arm, "ready": ch.ready,
                           "c2": ~((ch.c2_delivery_pct >= 99.9) & (ch.c2_p95_ms <= 50)),
                           "tel": ~(ch.telemetry_aoi_ms <= 1000),
                           "sens": ~((ch.lidar_delivery_pct >= 95) & (ch.thermal_delivery_pct >= 95)),
                           "vid": ~((ch.video_mbps >= 0.48) & (ch.video_frames_pct >= 95))}))
d = pd.concat(P)
rec = ~(d.c2 | d.tel | d.sens | d.vid)
nr = d[d.ready == 0].assign(video_only=lambda x: x.vid & ~x.c2 & ~x.tel & ~x.sens)
with open(OUT, "w") as f:
    f.write(f"robot-seconds {len(d)}; recomputed == logged ready: {(rec.astype(int) == d.ready).mean() * 100:.2f}%\n")
    f.write("share (%) of NOT-ready robot-seconds in which each requirement fails, B0+B1:\n")
    g = nr.groupby("cond")[["c2", "tel", "sens", "vid", "video_only"]].mean().mul(100).round(1)
    g["n"] = nr.groupby("cond").size()
    f.write(g.to_string() + "\n")
    f.write("pooled: " + nr[["c2", "tel", "sens", "vid", "video_only"]].mean().mul(100).round(1).to_string() + "\n")
print(OUT.read_text())
