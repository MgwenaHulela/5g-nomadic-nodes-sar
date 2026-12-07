#!/usr/bin/env python3
"""Results figures and tables for paper/v2, regenerated from the run logs.
Run from the repo root:   python3 paper/v2/figs/make_results.py

Only valid v3 runs are used: full length (>= 90 % of the planned rows),
not listed in scripts/mission/excluded_runs.txt, not smoke/test runs.
Readiness is the logged duty_ready (default thresholds); the analysis's
own recomputation agrees with it on every second (checked 15-16 Nov).

Outputs (paper/v2/figs/):
  tab_baselines.tex       B0 vs B1 per condition + paired B1-B0 bootstrap CI
  fig_ready_vs_loss.pdf   readiness against the uplink loss applied to the emulator
  fig_loss_causes.pdf     which duty-readiness condition fails, per condition
  fig_stranded.pdf        one robot behind a ridge: its link and the team's readiness
  results_numbers.txt     every number quoted in the text, with its source
"""
import glob
import json
import os
import sys
from pathlib import Path

import numpy as np
import pandas as pd

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "paper" / "figs"))
import style                                                      # noqa: E402
import matplotlib.pyplot as plt                                   # noqa: E402

OUT = Path(__file__).resolve().parent
R = ["alpha", "bravo", "charlie", "delta"]
UL = {"alpha": "gnb_ue0_alpha_ul", "bravo": "gnb_ue1_bravo_ul",
      "charlie": "gnb_ue2_charlie_ul", "delta": "gnb_ue3_delta_ul"}
COND = ["rural", "hilly", "urban", "damaged0", "damaged30", "forest"]
COND_LABEL = {"rural": "Rural", "hilly": "Hilly", "urban": "Urban", "damaged0": "Damaged 0 dB",
              "damaged30": "Damaged 30 dB", "forest": "Forest"}
VERSION = "v3"
TZ_LOCAL = "Africa/Johannesburg"          # channel logs are local time, mission logs UTC
B = 10_000
RNG = np.random.default_rng(20261116)
NUMBERS = []


def note(key, value, src):
    NUMBERS.append(f"{key} = {value}    [{src}]")


def excluded():
    p = REPO / "scripts/mission/excluded_runs.txt"
    return {l.strip() for l in open(p) if l.strip() and not l.startswith("#")}


def load_runs():
    excl, runs = excluded(), []
    for s in ("s1", "s2"):
        for js in glob.glob(str(REPO / f"logs/stacks/{s}/mission_g3_*_{VERSION}_*.json")):
            meta = json.load(open(js))
            rid = meta["run_id"]
            if rid in excl or meta.get("duration_s", 0) < 1200:
                continue
            m = pd.read_csv(js[:-5] + ".csv", low_memory=False)
            if len(m) < 0.9 * meta["duration_s"]:
                continue
            m = m[m.t_s >= meta.get("warmup_s", 20)].reset_index(drop=True)
            runs.append(dict(stack=s, rid=rid, cond=rid.split("_")[1], policy=meta["policy"],
                             seed=meta["seed"], m=m))
    return runs


def ready_matrix(m):
    return pd.concat([m[f"{r}_duty_ready"].fillna(0).astype(bool) for r in R], axis=1)


def longest(b):
    best = cur = 0
    for v in b:
        cur = cur + 1 if v else 0
        best = max(best, cur)
    return best


def boot_ci(d):
    d = np.asarray(d, float)
    if len(d) < 2:
        return (np.nan, np.nan)
    means = RNG.choice(d, (B, len(d))).mean(axis=1)
    return tuple(np.percentile(means, [2.5, 97.5]))


# ── Table: baselines ─────────────────────────────────────────────────────────
def tab_baselines(runs):
    rows, per = [], []
    for run in runs:
        if run["policy"] not in ("hover", "centroid"):
            continue
        rd = ready_matrix(run["m"])
        per.append(dict(cond=run["cond"], pol=run["policy"], seed=run["seed"],
                        all4=100 * rd.all(axis=1).mean(), ge3=100 * (rd.sum(axis=1) >= 3).mean(),
                        worst=100 * rd.mean().min(), outage=max(longest(~rd[c]) for c in rd)))
    df = pd.DataFrame(per)
    for c in COND:
        sub = df[df.cond == c]
        h, ce = sub[sub.pol == "hover"].set_index("seed"), sub[sub.pol == "centroid"].set_index("seed")
        seeds = sorted(set(h.index) & set(ce.index))
        if not seeds:
            continue
        h, ce = h.loc[seeds], ce.loc[seeds]          # paired seeds only, in every column
        d = (ce.loc[seeds, "all4"] - h.loc[seeds, "all4"]).values if seeds else np.array([])
        lo, hi = boot_ci(d)
        if len(d) < 3:                      # a 2-point bootstrap is only the range: no verdict yet
            verdict = "--"
        else:
            verdict = "B1 higher" if lo > 0 else ("B0 higher" if hi < 0 else "not est.")
        f = lambda x, k: f"{x[k].mean():.1f}" if len(x) else "--"
        ci = f"[{lo:+.1f}, {hi:+.1f}]" if len(d) >= 2 else "--"
        rows.append([COND_LABEL[c], f(h, "all4"), f(ce, "all4"), f(h, "ge3"), f(ce, "ge3"),
                     f(h, "worst"), f(ce, "worst"),
                     f"{d.mean():+.1f}" if len(d) else "--", ci, f"{len(d)}", verdict])
        note(f"baselines {c} B1-B0 all4 per seed", list(np.round(d, 1)), "tab_baselines")
    style.tex_table(str(OUT / "tab_baselines.tex"),  # header says make_results.py
                    ["Condition", "\\multicolumn{2}{c}{$R_{\\mathrm{all}}$ \\%}", "\\multicolumn{2}{c}{$\\geq$3 of 4 \\%}",
                     "\\multicolumn{2}{c}{Worst robot \\%}", "B1$-$B0", "95\\,\\% CI", "$n$", "Verdict"],
                    rows, "@{}lrrrrrrrcrl@{}",
                    note="columns per metric: B0, B1; n = paired seeds")
    # second header row (B0/B1) inserted after \toprule's header line
    p = OUT / "tab_baselines.tex"
    s = p.read_text().replace("\\midrule\n", " & B0 & B1 & B0 & B1 & B0 & B1 & & & & \\\\\n\\midrule\n", 1)
    p.write_text(s)
    return df


# ── Figure: readiness vs applied uplink loss ────────────────────────────────
def channel_log(stack):
    cb = pd.read_csv(REPO / f"logs/stacks/{stack}/channel_bridge_log.csv", low_memory=False)
    cb["ts"] = pd.to_datetime(cb.timestamp, errors="coerce", format='ISO8601').dt.tz_localize(TZ_LOCAL, ambiguous="NaT").dt.tz_convert(None)
    return cb.dropna(subset=["ts"]).set_index("ts").sort_index()


def g3_log(stack):
    g = pd.read_csv(REPO / f"logs/stacks/{stack}/g3_channel_log.csv", low_memory=False)
    g["ts"] = pd.to_datetime(g.timestamp, errors="coerce", format='ISO8601').dt.tz_localize(TZ_LOCAL, ambiguous="NaT").dt.tz_convert(None)
    return g.dropna(subset=["ts"])


def fig_ready_vs_loss(runs):
    """x = MODELLED uplink loss, clamp(PL - 91, 0, 45) dB (eq. map), from the
    channel model's path loss; not the applied value, which is smoothed and
    overridden to 5 dB while the sync assist helps a lost UE (16 Nov: those
    assist seconds made a spurious dip at 2.5-5 dB)."""
    gs = {s: g3_log(s) for s in ("s1", "s2")}
    rows = []
    for run in runs:
        m = run["m"]
        ts = pd.to_datetime(m.timestamp, format='ISO8601').dt.tz_convert(None)
        g = gs[run["stack"]]
        for r in R:
            x = g[g.robot == r].set_index("ts").sort_index()
            pl = x.pl_db.reindex(ts, method="nearest", tolerance=pd.Timedelta("5s")).values
            rows.append(pd.DataFrame({"ul": np.clip(pl - 91.0, 0, 45), "ready": m[f"{r}_duty_ready"].values,
                                      "agl": m.uav_agl.values, "mh": m.mh_up.values}))
    d = pd.concat(rows).dropna()
    d = d[(d.agl > 5) & (d.mh == 1)]
    edges = [0, 2.5, 5, 7.5, 10, 12.5, 15, 17.5, 20, 22.5, 25, 27.5, 30, 46]
    d["bin"] = pd.cut(d.ul, edges, include_lowest=True)
    g = d.groupby("bin", observed=True).ready.agg(["mean", "size"])
    mids = [(i.left + min(i.right, 32.5)) / 2 for i in g.index]
    style.setup()
    fig, ax = plt.subplots(figsize=(style.COL_W, 1.7))
    ax.plot(mids, 100 * g["mean"], marker="o", ms=3, color="0")
    ax.set_xlabel("Modelled uplink loss at the emulator $L_e^{\\mathrm{UL}}$ (dB)")
    ax.set_ylabel("Robot ready (%)")
    ax.set_ylim(0, 100)
    ax.axvline(28, ls=":", color="0.5", lw=0.7)
    ax.text(28.4, 88, "hold limit\n(Table I)", fontsize=6, color="0.4")
    fig.savefig(OUT / "fig_ready_vs_loss.pdf")
    plt.close(fig)
    note("ready vs UL loss robot-seconds", len(d), "fig_ready_vs_loss")
    for i, (mu, n) in g.iterrows():
        note(f"ready% at modelled UL loss {i}", f"{100*mu:.1f} (n={n})", "fig_ready_vs_loss")


# ── Figure: which condition fails ────────────────────────────────────────────
CRIT = [("C2 delivery", lambda g: (g("c2_dl_deliv_pct") < 99.9) | g("c2_dl_deliv_pct").isna()),
        ("C2 delay", lambda g: g("c2_dl_p95_ms") > 50),
        ("Telemetry AoI", lambda g: (g("telem_aoi_ms") > 1000) | g("telem_aoi_ms").isna()),
        ("LiDAR/thermal", lambda g: (g("lidar_deliv_pct") < 95) | g("lidar_deliv_pct").isna()
         | (g("thermal_deliv_pct") < 95) | g("thermal_deliv_pct").isna()),
        ("Video", lambda g: (g("vid_mbps") < 0.48) | g("vid_mbps").isna() | (g("vid_frames_pct") < 95)
         | g("vid_frames_pct").isna())]


def fig_loss_causes(runs):
    share = {}
    for c in COND:
        tot = {k: 0 for k, _ in CRIT}
        n = 0
        for run in runs:
            if run["cond"] != c or run["policy"] not in ("hover", "centroid"):
                continue
            m = run["m"]
            for r in R:
                g = lambda k: m[f"{r}_{k}"]
                nr = m[f"{r}_duty_ready"].fillna(0) == 0
                n += int(nr.sum())
                for k, f in CRIT:
                    tot[k] += int((f(g) & nr).sum())
        if n:
            share[c] = {k: 100 * v / n for k, v in tot.items()}
            for k, v in share[c].items():
                note(f"not-ready share failing {k} in {c}", f"{v:.1f}%", "fig_loss_causes")
    if not share:
        return
    style.setup()
    fig, ax = plt.subplots(figsize=(style.COL_W, 1.9))
    conds = list(share)
    w = 0.16
    for i, (k, _) in enumerate(CRIT):
        ax.bar(np.arange(len(conds)) + (i - 2) * w, [share[c][k] for c in conds], w,
               color=["0.0", "0.3", "0.5", "0.7", "0.88"][i], edgecolor="0", lw=0.3, label=k)
    ax.set_xticks(range(len(conds)), [COND_LABEL[c].replace(" 0 dB", "\n0 dB").replace(" 30 dB", "\n30 dB") for c in conds])
    ax.set_ylabel("Not-ready seconds failing it (%)")
    ax.set_ylim(0, 105)
    ax.legend(ncol=3, loc="upper center", bbox_to_anchor=(0.5, 1.28))
    fig.savefig(OUT / "fig_loss_causes.pdf")
    plt.close(fig)


# ── Figure: one stranded robot ───────────────────────────────────────────────
def fig_stranded(runs, rid="g3_hilly_hover_v3_s1794100001", robot="alpha"):
    run = next((x for x in runs if x["rid"] == rid), None)
    if run is None:
        return
    m = run["m"]
    g3 = pd.read_csv(REPO / f"logs/stacks/{run['stack']}/g3_channel_log.csv")
    g3["ts"] = pd.to_datetime(g3.timestamp, format='ISO8601').dt.tz_localize(TZ_LOCAL).dt.tz_convert(None)
    x = g3[g3.robot == robot].set_index("ts").sort_index()
    ts = pd.to_datetime(m.timestamp, format='ISO8601').dt.tz_convert(None)
    pl = x.pl_db.reindex(ts, method="nearest", tolerance=pd.Timedelta("5s")).values
    rd = ready_matrix(m)
    style.setup()
    fig, (a1, a2) = plt.subplots(2, 1, figsize=(style.COL_W, 2.0), sharex=True,
                                 gridspec_kw={"height_ratios": [1.3, 1]})
    a1.plot(m.t_s, pl, color="0", lw=0.7)
    a1.set_ylabel("Path loss (dB)")
    a2.fill_between(m.t_s, 0, rd[f"{robot}_duty_ready"].astype(int), step="mid", color="0.6",
                    label=f"{robot} ready")
    a2.plot(m.t_s, rd.all(axis=1).astype(int) * 0.5, color="0", lw=0.7, drawstyle="steps-mid",
            label="all four ready (×0.5)")
    a2.set_yticks([])
    a2.set_xlabel("Mission time (s)")
    a2.set_ylim(-0.05, 1.6)
    a2.legend(loc="upper left", ncol=2, fontsize=6)
    fig.savefig(OUT / "fig_stranded.pdf")
    plt.close(fig)
    note(f"stranded example {rid} {robot} PL range", f"{np.nanmin(pl):.0f}-{np.nanmax(pl):.0f} dB", "fig_stranded")


# ── Table: per-robot trade-off under B1 ──────────────────────────────────────
def tab_robots(runs):
    """Paired seeds: per run, each robot's ready share; worst and best robot
    of the team, and their change B0 -> B1 (ranks taken within each run)."""
    per = {}
    for run in runs:
        if run["policy"] in ("hover", "centroid"):
            rd = ready_matrix(run["m"]).mean() * 100
            per[(run["cond"], run["seed"], run["policy"])] = rd.values
    rows = []
    for c in COND:
        seeds = sorted({s for (cc, s, p) in per if cc == c and (cc, s, "hover") in per and (cc, s, "centroid") in per})
        if not seeds:
            continue
        h = np.array([per[(c, s, "hover")] for s in seeds])
        b = np.array([per[(c, s, "centroid")] for s in seeds])
        hw, bw, hb, bb = h.min(1).mean(), b.min(1).mean(), h.max(1).mean(), b.max(1).mean()
        # robots that gain / lose more than 5 points (same robot, same seed)
        dd = (b - h).ravel()
        rows.append([COND_LABEL[c], f"{hw:.1f}", f"{bw:.1f}", f"{hb:.1f}", f"{bb:.1f}",
                     f"{(dd > 5).sum()}/{len(dd)}", f"{(dd < -5).sum()}/{len(dd)}", f"{len(seeds)}"])
        note(f"robots {c} worst B0->B1", f"{hw:.1f}->{bw:.1f}", "tab_robots")
        note(f"robots {c} best B0->B1", f"{hb:.1f}->{bb:.1f}", "tab_robots")
        note(f"robots {c} per-robot change B1-B0", list(np.round(dd, 1)), "tab_robots")
    style.tex_table(str(OUT / "tab_robots.tex"),
                    ["Condition", "\\multicolumn{2}{c}{Worst robot \\%}", "\\multicolumn{2}{c}{Best robot \\%}",
                     "Robots $+$", "Robots $-$", "$n$"], rows, "@{}lrrrrccc@{}")
    p = OUT / "tab_robots.tex"
    s = p.read_text().replace("\\midrule\n", " & B0 & B1 & B0 & B1 & & & \\\\\n\\midrule\n", 1)
    p.write_text(s.replace(s.splitlines()[0], "% generated by make_results.py -- do not edit", 1))


# ── Recovery after a robot regains coverage ──────────────────────────────────
def recovery(runs, out_db=28.0, back_db=20.0, hold_s=5):
    """Episodes: modelled UL loss > out_db for >= 10 s, then back below
    back_db. Recovery = seconds from 'back below' to the first second from
    which the robot stays ready for hold_s seconds. Also the condition that
    was last to recover (the one failing in the final not-ready second)."""
    gs = {s: g3_log(s) for s in ("s1", "s2")}
    rec, last = [], {k: 0 for k, _ in CRIT}
    for run in runs:
        m = run["m"]
        ts = pd.to_datetime(m.timestamp, format='ISO8601').dt.tz_convert(None)
        g = gs[run["stack"]]
        for r in R:
            x = g[g.robot == r].set_index("ts").sort_index()
            ul = np.clip(x.pl_db.reindex(ts, method="nearest", tolerance=pd.Timedelta("5s")).values - 91, 0, 45)
            rd = m[f"{r}_duty_ready"].fillna(0).values.astype(int)
            out_run, i, n = 0, 0, len(m)
            while i < n:
                if ul[i] > out_db:
                    out_run += 1
                elif out_run >= 10 and ul[i] < back_db:
                    j = i
                    while j < n - hold_s and not rd[j:j + hold_s].all():
                        j += 1
                    if j < n - hold_s:
                        rec.append(j - i)
                        if j > i:
                            gg = lambda k: m[f"{r}_{k}"].iloc[j - 1:j]
                            for k, f in CRIT:
                                last[k] += int(f(gg).iloc[0])
                    out_run = 0
                else:
                    if ul[i] < back_db:
                        out_run = 0
                i += 1
    if rec:
        q = np.percentile(rec, [25, 50, 75])
        note("recovery episodes", len(rec), "recovery")
        note("recovery s median [IQR]", f"{q[1]:.0f} [{q[0]:.0f}, {q[2]:.0f}]", "recovery")
        note("recovery s max", f"{max(rec)}", "recovery")
        for k, v in last.items():
            note(f"last condition to recover: {k}", v, "recovery")


# ── Cost of moving the cell ──────────────────────────────────────────────────
def tab_cost(runs):
    sa = {}
    for s in ("s1", "s2"):
        p = REPO / f"logs/stacks/{s}/sync_assist_log.csv"
        try:
            d = pd.read_csv(p, header=None, low_memory=False)
            d = d[d[2] == "assist_start"]
            d["ts"] = pd.to_datetime(d[0], errors="coerce", format='ISO8601').dt.tz_localize(TZ_LOCAL, ambiguous="NaT").dt.tz_convert(None)
            sa[s] = d.dropna(subset=["ts"])
        except Exception:                                      # noqa: BLE001
            sa[s] = pd.DataFrame(columns=["ts"])
    rows = []
    for pol, label in (("hover", "B0 hover"), ("centroid", "B1 centroid"), ("ai", "AI"), ("oracle", "Oracle")):
        sel = [r for r in runs if r["policy"] == pol]
        if not sel:
            continue
        dist, snr, down, agl, nsa = [], [], [], [], []
        for run in sel:
            m = run["m"]
            dist.append(float(np.hypot(np.diff(m.uav_x), np.diff(m.uav_y)).sum() + np.abs(np.diff(m.uav_z)).sum()))
            snr.append(m.mh_snr_db.median())
            down.append(100 * (m.mh_up == 0).mean())
            agl.append(m.uav_agl.median())
            ts = pd.to_datetime(m.timestamp, format='ISO8601').dt.tz_convert(None)
            a = sa[run["stack"]]
            nsa.append(int(((a.ts >= ts.min()) & (a.ts <= ts.max())).sum()))
        rows.append([label, f"{len(sel)}", f"{np.mean(dist):.0f}", f"{np.mean(snr):.1f}", f"{np.mean(down):.2f}",
                     f"{np.mean(agl):.0f}", f"{np.mean(nsa):.1f}"])
        note(f"cost {pol}: runs, dist m, mh SNR dB, mh down %, AGL m, sync assists/run", rows[-1][1:], "tab_cost")
    style.tex_table(str(OUT / "tab_cost.tex"),
                    ["Arm", "Runs", "Flown (m)", "Midhaul SNR (dB)", "Midhaul down (\\%)", "Height (m)",
                     "Sync assists/run"], rows, "@{}lrrrrrr@{}")
    p = OUT / "tab_cost.tex"
    s = p.read_text()
    p.write_text(s.replace(s.splitlines()[0], "% generated by make_results.py -- do not edit", 1))


# ── Table: sensitivity of the verdicts to the thresholds ───────────────────────
def tab_sensitivity():
    """Paired B1-B0 per condition under each threshold setting, from
    scripts/mission/analyse.py (same exclusions, full-length v3 runs only)."""
    import subprocess
    subprocess.run([sys.executable, str(REPO / "scripts/mission/analyse.py"), "logs/stacks/s1", "logs/stacks/s2"],
                   cwd=REPO, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, check=True)
    d = pd.read_csv(REPO / "logs/g3_results_per_run.csv")
    d = d[d.policy.isin(["hover", "centroid"])]
    rows = []
    for c in COND:
        sub, cells = d[d.cond == c], [COND_LABEL[c]]
        for st in ("default", "strict", "loose", "ontime"):
            h = sub[sub.policy == "hover"].set_index("seed")[f"{st}_all4"]
            b = sub[sub.policy == "centroid"].set_index("seed")[f"{st}_all4"]
            k = sorted(set(h.index) & set(b.index))
            dd = (b[k] - h[k]).values
            lo, hi = boot_ci(dd)
            v = "" if len(dd) < 3 else ("$^{*}$" if (lo > 0 or hi < 0) else "")
            cells.append(f"{dd.mean():+.1f}{v}" if len(dd) else "--")
            note(f"sensitivity {c} {st} B1-B0 mean [CI]", f"{dd.mean():+.1f} [{lo:+.1f}, {hi:+.1f}] n={len(dd)}", "tab_sensitivity")
        rows.append(cells)
    style.tex_table(str(OUT / "tab_sensitivity.tex"), ["Condition", "Default", "Strict", "Loose", "On-time"],
                    rows, "@{}lrrrr@{}")
    p = OUT / "tab_sensitivity.tex"
    t = p.read_text()
    p.write_text(t.replace(t.splitlines()[0], "% generated by make_results.py -- do not edit", 1))


if __name__ == "__main__":
    runs = load_runs()
    note("valid v3 runs used", len(runs), "load_runs")
    tab_baselines(runs)
    fig_ready_vs_loss(runs)
    fig_loss_causes(runs)
    fig_stranded(runs)
    tab_robots(runs)
    recovery(runs)
    tab_cost(runs)
    tab_sensitivity()
    (OUT / "results_numbers.txt").write_text("\n".join(NUMBERS) + "\n")
    print("\n".join(NUMBERS[:6]), f"\n... {len(NUMBERS)} numbers -> results_numbers.txt")
