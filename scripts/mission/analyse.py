#!/usr/bin/env python3
"""Analysis of the new experiments, implementing the decision rule fixed on
14 Nov (design doc, section 4) BEFORE any evaluation run.

Per run (mission_<run_id>.csv, warm-up dropped), at the default, strict and
loose duty-ready settings:
  all-4 ready %, >=3-of-4 ready %, per-robot and worst-robot ready %,
  longest outage of any robot (s), median time to restore (s).
Per condition and contrast (AI vs B1 primary, AI vs B0 secondary):
  per-seed paired differences in all-4 ready %; 95 % CI of their mean by
  bootstrap over SEEDS; "AI beats" only if the CI excludes 0, else
  "not established". Per-condition verdicts are exploratory; no pooled claim.

    python3 scripts/mission/analyse.py logs/stacks/s1 logs/stacks/s2 > report.md
"""
import glob
import json
import os
import sys

import numpy as np
import pandas as pd

ROBOTS = ["alpha", "bravo", "charlie", "delta"]
# C2 = command reaching the robot (one-way downlink), revised 14 Nov (option 2)
SETTINGS = {
    "default": dict(c2_deliv=99.9, c2_col="c2_dl_p95_ms", c2_ms=50, aoi=1000, sens=95),
    "strict": dict(c2_deliv=99.9, c2_col="c2_dl_p99_ms", c2_ms=50, aoi=500, sens=99),
    "loose": dict(c2_deliv=99.0, c2_col="c2_dl_p95_ms", c2_ms=100, aoi=2000, sens=90),
}
# Sensitivity analysis, added 15 Nov before any v2 baseline/AI result was
# read: "on-time video" = default thresholds plus the second's mean video
# latency <= 1 s (frames that arrive late are useless to a remote operator).
# A latency-based approximation: the collector logs per-second mean latency,
# not per-frame arrival times. Reported beside the main result; the decision
# rule stays on the default setting.
SETTINGS["ontime"] = dict(SETTINGS["default"], vid_lat_ms=1000)
VID_MBPS, VID_FRAMES = 0.48, 95.0
MIN_DURATION_S = float(os.environ.get("ANALYSE_MIN_DURATION_S", "1200"))   # planned run length
VERSION = os.environ.get("ANALYSE_VERSION", "v3")   # run-set version; pre-fix runs are never pooled
rng = np.random.default_rng(0)


def ready_matrix(d, s):
    out = {}
    for r in ROBOTS:
        n = lambda k: pd.to_numeric(d[f"{r}_{k}"], errors="coerce")   # noqa: E731
        out[r] = ((n("c2_dl_deliv_pct") >= s["c2_deliv"]) & (n(s["c2_col"]) <= s["c2_ms"])
                  & (n("telem_aoi_ms") <= s["aoi"]) & (n("lidar_deliv_pct") >= s["sens"])
                  & (n("thermal_deliv_pct") >= s["sens"]) & (n("vid_mbps") >= VID_MBPS)
                  & (n("vid_frames_pct") >= VID_FRAMES)
                  & ((n("vid_latency_ms") <= s["vid_lat_ms"]) if "vid_lat_ms" in s else True)).fillna(False).values
    return pd.DataFrame(out)


def outages(x):
    """Lengths (s) of not-ready runs, and time to restore of each."""
    runs, cur = [], 0
    for v in x:
        if not v:
            cur += 1
        elif cur:
            runs.append(cur)
            cur = 0
    if cur:
        runs.append(cur)
    return runs


def run_metrics(csv_path, meta):
    d = pd.read_csv(csv_path, low_memory=False)
    d = d[d.t_s > meta.get("warmup_s", 20)].reset_index(drop=True)
    out = {"rows": len(d)}
    for name, s in SETTINGS.items():
        R = ready_matrix(d, s)
        n = R.sum(1)
        out[f"{name}_all4"] = 100 * float((n == 4).mean())
        out[f"{name}_3of4"] = 100 * float((n >= 3).mean())
        per = {r: 100 * float(R[r].mean()) for r in ROBOTS}
        out[f"{name}_worst"] = min(per.values())
        for r in ROBOTS:
            out[f"{name}_{r}"] = per[r]
        o = [x for r in ROBOTS for x in outages(R[r].values)]
        out[f"{name}_longest_outage_s"] = max(o) if o else 0
        out[f"{name}_median_restore_s"] = float(np.median(o)) if o else 0.0
    return out


def boot_ci(diffs, B=10000):
    diffs = np.asarray(diffs, float)
    if len(diffs) < 2:
        return (np.nan, np.nan)
    m = [rng.choice(diffs, len(diffs)).mean() for _ in range(B)]
    return tuple(np.percentile(m, [2.5, 97.5]))



def excluded_runs():
    """Run IDs listed in scripts/mission/excluded_runs.txt (bad runs, logs kept)."""
    p = os.path.join(os.path.dirname(os.path.abspath(__file__)), "excluded_runs.txt")
    try:
        return {l.strip() for l in open(p) if l.strip() and not l.startswith("#")}
    except OSError:
        return set()


def main():
    rows = []
    excl = excluded_runs()
    for d in sys.argv[1:] or ["logs/stacks/s1", "logs/stacks/s2"]:
        for js in glob.glob(f"{d}/mission_g3_*.json"):
            meta = json.load(open(js))
            if f"_{VERSION}_" not in meta["run_id"] or meta["run_id"] in excl:
                continue
            if meta.get("duration_s", 0) < MIN_DURATION_S:
                continue                      # 5-min smoke runs are not part of the evaluation
            csvp = js[:-5] + ".csv"
            try:
                if sum(1 for _ in open(csvp)) - 1 < 0.9 * meta["duration_s"]:
                    continue                  # unfinished (still running) or short run
                m = run_metrics(csvp, meta)
            except (OSError, ValueError, KeyError):
                continue
            cond = meta["run_id"].split("_")[1]
            rows.append(dict(cond=cond, policy=meta["policy"], seed=meta["seed"], run_id=meta["run_id"], **m))
    if not rows:
        sys.exit("no runs")
    df = pd.DataFrame(rows)
    df.to_csv("logs/g3_results_per_run.csv", index=False)
    print("# Results (generated by scripts/mission/analyse.py)\n")
    print("Per-run metrics: logs/g3_results_per_run.csv\n")
    for setting in SETTINGS:
        print(f"## {setting} thresholds: all-4 ready %, mean over seeds (n)\n")
        piv = df.pivot_table(index="cond", columns="policy", values=f"{setting}_all4", aggfunc=["mean", "count"])
        try:
            print(piv.round(1).to_markdown(), "\n")
        except ImportError:                   # tabulate not installed
            print(piv.round(1).to_string(), "\n")
    print("## Decision rule (default thresholds): AI vs baseline, paired by seed\n")
    print("| condition | contrast | per-seed differences (pp) | mean | 95 % CI over seeds | verdict |")
    print("| --- | --- | --- | --- | --- | --- |")
    for cond in sorted(df.cond.unique()):
        sub = df[df.cond == cond]
        for base, label in (("centroid", "AI vs B1 (primary)"), ("hover", "AI vs B0")):
            a = sub[sub.policy == "ai"].set_index("seed")["default_all4"]
            b = sub[sub.policy == base].set_index("seed")["default_all4"]
            seeds = sorted(set(a.index) & set(b.index))
            if not seeds:
                continue
            diffs = [a[s] - b[s] for s in seeds]
            lo, hi = boot_ci(diffs)
            verdict = ("AI better" if lo > 0 else "AI worse" if hi < 0 else "not established") \
                if len(seeds) >= 2 else "too few seeds"
            print(f"| {cond} | {label} | {', '.join(f'{x:+.1f}' for x in diffs)} | {np.mean(diffs):+.1f} | "
                  f"[{lo:+.1f}, {hi:+.1f}] | {verdict} (n={len(seeds)}) |")
    print("\n## Sensitivity: on-time video (mean video latency <= 1 s), AI vs B1\n")
    print("| condition | per-seed differences (pp) | mean | 95 % CI over seeds |")
    print("| --- | --- | --- | --- |")
    for cond in sorted(df.cond.unique()):
        sub = df[df.cond == cond]
        a = sub[sub.policy == "ai"].set_index("seed")["ontime_all4"]
        b = sub[sub.policy == "centroid"].set_index("seed")["ontime_all4"]
        seeds = sorted(set(a.index) & set(b.index))
        if not seeds:
            continue
        diffs = [a[x] - b[x] for x in seeds]
        lo, hi = boot_ci(diffs)
        print(f"| {cond} | {', '.join(f'{x:+.1f}' for x in diffs)} | {np.mean(diffs):+.1f} | [{lo:+.1f}, {hi:+.1f}] |")
    print("\nPer-condition verdicts are exploratory; no pooled claim (design doc).")


if __name__ == "__main__":
    main()
