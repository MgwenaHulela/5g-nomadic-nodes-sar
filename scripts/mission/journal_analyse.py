#!/usr/bin/env python3
"""Journal campaign analysis (23 Nov 2026). Read-only on the logs.

Reads summary_g3_*_j1_s*.json (mission_runner.py) from every stack's logs,
keeps runs whose job verdict is OK and that are not in excluded_runs.txt, and
reports per condition and arm, then paired contrasts over the 10 seeds:

  E1 primary    AI-Full - B2     (what learning adds beyond midhaul protection)
  E1 secondary  AI-Full - B1, B2 - B1, AI-Full - AI-Offline
  E2  AI-LOWO (model without the test world) - AI-Full, AI-LOWO - B2
  E3  (damaged10/20) AI-Full - B2, B2 - B1, AI-Full - B1
  E4  Oracle - AI-Full, Oracle - B2
  E5  antenna 0.15 m and 1.0 m vs 0.3 m (E1 runs, same seeds), B2 and AI-Full
  A3  (2 Dec, amendment) B0 hover on the same seeds: AI-Full - B0, B2 - B0, B1 - B0
Paired bootstrap of the mean difference over seeds (10 000 resamples, fixed
RNG per contrast); a 95 % CI that includes 0 = not established.

    python3 scripts/mission/journal_analyse.py [--out DIR] [--logs GLOB]
Outputs (DIR, default paper/journal/results/): journal_per_run.csv,
journal_arms.csv, journal_contrasts.csv, journal_report.txt
"""
import argparse
import glob
import json
from pathlib import Path

import numpy as np
import pandas as pd

REPO = Path(__file__).resolve().parents[2]
ARMS = {"hover": "B0", "centroid": "B1", "centroid_mh": "B2", "ai_offline": "AI-Offline", "ai": "AI-Full",
        "ai_lowo": "AI-LOWO", "oracle": "Oracle",
        "centroid_mh_ant015": "B2 ant 0.15 m", "centroid_mh_ant100": "B2 ant 1.0 m",
        "ai_ant015": "AI-Full ant 0.15 m", "ai_ant100": "AI-Full ant 1.0 m"}
CONTRASTS = [("ai", "centroid_mh", "E1 primary"), ("ai", "centroid", "E1"), ("centroid_mh", "centroid", "E1"),
             ("ai", "ai_offline", "E1"), ("ai_lowo", "ai", "E2"), ("ai_lowo", "centroid_mh", "E2"),
             ("oracle", "ai", "E4"), ("oracle", "centroid_mh", "E4"),
             ("centroid_mh_ant015", "centroid_mh", "E5"), ("centroid_mh_ant100", "centroid_mh", "E5"),
             ("ai_ant015", "ai", "E5"), ("ai_ant100", "ai", "E5"),
             ("ai", "hover", "A3"), ("centroid_mh", "hover", "A3"), ("centroid", "hover", "A3"),
             ("ai_offline", "hover", "A3"), ("ai_lowo", "hover", "A3"), ("oracle", "hover", "A3")]
# E3 uses the E1 contrasts on the damaged10/20 conditions (no AI-Offline arm there)
METRICS = [("duty_all_pct", "R_all duty (%)", 1), ("crit_all_pct", "R_all critical (%)", 1),
           ("duty_worst_robot_pct", "worst robot duty (%)", 1), ("crit_worst_robot_pct", "worst robot critical (%)", 1),
           ("duty_max_outage_s", "longest robot outage (s)", -1), ("duty_team_longest_outage_s", "longest team outage (s)", -1),
           ("f1_s_below_18db", "midhaul < 18 dB (s)", -1), ("f1_s_down", "midhaul down (s)", -1),
           ("f1_pkts_dropped", "F1 packets dropped", -1), ("flown_m", "distance flown (m)", -1),
           ("ctrl_compute_ms_p95", "controller p95 (ms)", -1), ("ctrl_guard_trips", "guard trips", -1)]
B, RNG_SEED = 10_000, 20261123
# Below MIN_PAIRS seeds a bootstrap CI is just the spread of a few numbers
# (with 2 pairs of the same sign it never covers 0): report it as "too few".
MIN_PAIRS = 5


def verdicts():
    v = {}
    # journal_b0 (2 Dec): amendment A3, B0 hover runs on the same frozen stack
    for f in glob.glob(str(Path.home() / "sar_queue/journal/*/*.job")) + \
            glob.glob(str(Path.home() / "sar_queue/journal_b0/*/*.job")):
        # failed_requeued/ keeps the original job file of a run that failed at
        # bring-up and was re-queued (26 Nov); its STACK_FAILED verdict is stale
        if Path(f).parent.name == "failed_requeued":
            continue
        kv = dict(ln.split("=", 1) for ln in Path(f).read_text().splitlines() if "=" in ln)
        if "RUN_ID" in kv:
            # VERDICT_REVIEW (24 Nov): a manual re-check that overrides an automatic
            # verdict, e.g. the channel check crashing on NUL bytes the 02:05 power-off
            # left in g3_channel_log.csv; its first word is the verdict
            rev = kv.get("VERDICT_REVIEW", "").split()
            v[kv["RUN_ID"]] = rev[0] if rev else kv.get("VERDICT", "")
    return v


def excluded():
    f = REPO / "scripts/mission/excluded_runs.txt"
    return {ln.split()[0] for ln in f.read_text().splitlines() if ln.strip() and not ln.startswith("#")} \
        if f.exists() else set()


def load(pattern):
    ver, exc, rows = verdicts(), excluded(), []
    for f in sorted(glob.glob(pattern)):
        s = json.loads(Path(f).read_text())
        rid = s["run_id"]
        if "_j1_" not in rid:
            continue
        cond = rid.split("_")[1]
        arm = rid[len(f"g3_{cond}_"):rid.index("_j1_")]          # policy + variant tag, e.g. ai_ant015
        row = {"run_id": rid, "cond": cond, "pol": arm, "seed": s["seed"],
               "verdict": ver.get(rid, "?"), "excluded": rid in exc, "seconds": s.get("seconds"),
               "uav_crash": uav_crashed(Path(f).parent / "g3runs" / rid / "mission.log")}
        for k, v in s.items():
            if isinstance(v, (int, float)) and not isinstance(v, bool):
                row[k] = v
        for k, v in (s.get("f1") or {}).items():
            row[f"f1_{k}"] = v
        for k, v in (s.get("controller") or {}).items():
            row[f"ctrl_{k}"] = v
        rows.append(row)
    return pd.DataFrame(rows).drop_duplicates("run_id", keep="last")


def uav_crashed(log):
    """True if the UAV control thread died (29 Nov): the run goes on with the
    robots and radio up, so the job verdict is OK, but the UAV is never commanded
    again (all 56 first E4 oracle runs: helper protocol crash; PX4 start failures)."""
    try:
        t = log.read_text(errors="replace")
    except OSError:
        return False
    return "Exception in thread" in t and "(uav_loop)" in t


def boot(d):
    d = np.asarray(d, float)
    if len(d) < 2:
        return np.nan, np.nan
    rng = np.random.default_rng(RNG_SEED)
    return tuple(np.percentile(rng.choice(d, (B, len(d))).mean(axis=1), [2.5, 97.5]))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=str(REPO / "paper/journal/results"))
    ap.add_argument("--logs", default=str(REPO / "logs/stacks/s*/summary_g3_*_j1_s*.json"))
    ap.add_argument("--assume-ok", action="store_true", help="testing only: ignore job verdicts")
    a = ap.parse_args()
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    df = load(a.logs)
    if df.empty:
        raise SystemExit(f"no journal summaries under {a.logs}")
    df.to_csv(out / "journal_per_run.csv", index=False)
    ok = df[((df.verdict == "OK") | a.assume_ok) & ~df.excluded & ~df.uav_crash]
    lines = [f"journal campaign: {len(df)} summaries, {len(ok)} valid (verdict OK, not excluded, UAV loop alive)",
             f"dropped for a dead UAV control thread: {sorted(df[df.uav_crash].run_id)}", ""]
    cnt = ok.groupby(["cond", "pol"]).size().unstack(fill_value=0)
    lines += ["valid runs per condition and arm:", cnt.rename(columns=ARMS).to_string(), ""]
    arms = ok.groupby(["cond", "pol"])[[m for m, _, _ in METRICS if m in ok]].agg(["mean", "std"])
    arms.to_csv(out / "journal_arms.csv")
    crow = []
    for cond in sorted(ok.cond.unique()):
        for a_, b_, kind in CONTRASTS:
            A = ok[(ok.cond == cond) & (ok.pol == a_)].set_index("seed")
            Bb = ok[(ok.cond == cond) & (ok.pol == b_)].set_index("seed")
            seeds = sorted(set(A.index) & set(Bb.index))
            for m, lab, good in METRICS:
                if m not in ok or not seeds:
                    continue
                d = (A.loc[seeds, m] - Bb.loc[seeds, m]).astype(float).dropna().values
                lo, hi = boot(d)
                est = bool(len(d) >= MIN_PAIRS and (lo > 0 or hi < 0))
                crow.append({"cond": cond, "contrast": f"{ARMS[a_]} - {ARMS[b_]}", "kind": kind, "metric": lab,
                             "n_pairs": len(d), "mean_diff": d.mean() if len(d) else np.nan,
                             "ci_lo": lo, "ci_hi": hi, "established": est,
                             "favours": (ARMS[a_] if np.sign(d.mean()) == good else ARMS[b_]) if est else ""})
    C = pd.DataFrame(crow)
    C.to_csv(out / "journal_contrasts.csv", index=False)
    for cond in sorted(ok.cond.unique()):
        lines.append(f"== {cond} ==")
        for _, r in C[C.cond == cond].iterrows():
            lines.append(f"  {r.contrast:<24} {r.metric:<28} n={r.n_pairs:<2} {r.mean_diff:+9.2f} "
                         f"[{r.ci_lo:+.2f}, {r.ci_hi:+.2f}] {'ESTABLISHED, favours ' + r.favours if r.established else ('not established' if r.n_pairs >= MIN_PAIRS else f'too few pairs (<{MIN_PAIRS})')}")
        lines.append("")
    (out / "journal_report.txt").write_text("\n".join(lines))
    print("\n".join(lines[:40]))
    print(f"-> {out}")


if __name__ == "__main__":
    main()
