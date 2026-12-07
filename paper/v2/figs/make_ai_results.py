#!/usr/bin/env python3
"""Five-seed results for all arms (17 Nov 2026), read-only on the logs.
Run from the repo root:   python3 paper/v2/figs/make_ai_results.py

Same run selection and readiness as make_results.py (valid v3 runs, logged
duty_ready, 20 s warm-up dropped). Paired bootstrap over seeds, 10 000
resamples, a fresh RNG (seed 20261116) per contrast so every CI is
reproducible on its own.

Outputs (paper/v2/figs/):
  tab_main5.tex         B0 vs B1, five seeds (replaces Table tab:main body)
  tab_ai.tex            B0, B1, AI, oracle; paired AI-B1, AI-B0; G_AI
  tab_ablation.tex      AI, offline-only, online-only (seeds 1-3)
  tab_cost5.tex         cost per arm, incl. midhaul time below gamma_min
  fig1_rall_by_condition.pdf   R_all per arm and condition, seeds as markers
  ai_results_numbers.txt       every number quoted in the text, with its source
"""
import sys
from pathlib import Path

import numpy as np
import pandas as pd

sys.path.insert(0, str(Path(__file__).resolve().parent))
import make_results as M                                         # noqa: E402
from make_results import style, plt                              # noqa: E402

OUT = M.OUT
B = 10_000
COND = ["rural", "hilly", "urban", "forest", "damaged0", "damaged30"]       # order of the paper's table
LBL = {"rural": "Rural", "hilly": "Hilly", "urban": "Urban", "forest": "Forest",
       "damaged0": "Rubble 0 dB", "damaged30": "Rubble 30 dB"}
ARMS = [("hover", "B0"), ("centroid", "B1"), ("ai", "AI"), ("oracle", "Oracle")]
NUM = []


def note(k, v, src):
    NUM.append(f"{k} = {v}    [{src}]")


def boot(d):
    d = np.asarray(d, float)
    if len(d) < 2:
        return (np.nan, np.nan)
    rng = np.random.default_rng(20261116)
    return tuple(np.percentile(rng.choice(d, (B, len(d))).mean(axis=1), [2.5, 97.5]))


def per_run(runs):
    rows = []
    for r in runs:
        m, rd = r["m"], M.ready_matrix(r["m"])
        dist = float(np.hypot(np.diff(m.uav_x), np.diff(m.uav_y)).sum() + np.abs(np.diff(m.uav_z)).sum())
        rows.append(dict(cond=r["cond"], pol=r["policy"], seed=r["seed"] % 100, rid=r["rid"],
                         all4=100 * rd.all(axis=1).mean(), ge3=100 * (rd.sum(axis=1) >= 3).mean(),
                         worst=100 * rd.mean().min(), outage=max(M.longest(~rd[c]) for c in rd),
                         flown=dist, mh_min=m.mh_snr_db.min(), mh_med=m.mh_snr_db.median(),
                         mh_lt18_s=int((m.mh_snr_db < 18).sum()), mh_down_s=int((m.mh_up == 0).sum())))
    return pd.DataFrame(rows)


def paired(df, c, a, b, col="all4"):
    x = df[(df.cond == c) & (df.pol == a)].set_index("seed")[col]
    y = df[(df.cond == c) & (df.pol == b)].set_index("seed")[col]
    k = sorted(set(x.index) & set(y.index))
    d = (x[k] - y[k]).values
    lo, hi = boot(d)
    return d, d.mean() if len(d) else np.nan, lo, hi


def fmt_d(m, lo, hi):
    star = "$^{*}$" if (lo > 0 or hi < 0) else ""
    return f"{m:+.1f} [{lo:.1f}, {hi:.1f}]{star}"


def ms(x):
    return f"{x.mean():.1f} $\\pm$ {x.std():.1f}"


def main():
    runs = M.load_runs()
    df = per_run(runs)
    df.to_csv(OUT / "ai_results_per_run.csv", index=False)
    note("valid v3 runs (all policies)", len(df), "load_runs")
    for pol in ["hover", "centroid", "ai", "oracle", "ai_offline", "ai_online", "explore"]:
        note(f"runs {pol}", int((df.pol == pol).sum()), "per_run")
    g = lambda c, p, col="all4": df[(df.cond == c) & (df.pol == p)][col]          # noqa: E731

    # Table: B0 vs B1 (five seeds), same columns as the paper's tab:main
    rows = []
    for c in COND:
        d, m, lo, hi = paired(df, c, "centroid", "hover")
        rows.append([LBL[c], f"{len(d)}", ms(g(c, "hover")), ms(g(c, "centroid")), fmt_d(m, lo, hi),
                     f"{g(c, 'hover', 'outage').mean():.1f}", f"{g(c, 'centroid', 'outage').mean():.1f}"])
        note(f"B1-B0 {c}: per-seed", np.round(d, 1).tolist(), "tab_main5")
        note(f"B1-B0 {c}: mean [CI]", f"{m:+.1f} [{lo:.1f}, {hi:.1f}]", "tab_main5")
        note(f"ge3 B1-B0 {c}", f"{g(c, 'centroid', 'ge3').mean() - g(c, 'hover', 'ge3').mean():+.1f}", "tab_main5")
        note(f"worst robot B0/B1 {c}", f"{g(c, 'hover', 'worst').mean():.1f} / {g(c, 'centroid', 'worst').mean():.1f}", "tab_main5")
    style.tex_table(str(OUT / "tab_main5.tex"),
                    ["Condition", "$n$", "B0", "B1", "$\\Delta$ B1", "Outage B0 (s)", "Outage B1 (s)"],
                    rows, "lcccccc")

    # Table: all arms
    rows = []
    for c in COND:
        b0, b1, ai, o = (g(c, p).mean() for p in ("hover", "centroid", "ai", "oracle"))
        d1, m1, l1, h1 = paired(df, c, "ai", "centroid")
        d0, m0, l0, h0 = paired(df, c, "ai", "hover")
        gap = o - b0
        G = f"{(ai - b0) / gap:.2f}" if gap > 5 else "--"
        Gb1 = f"{(b1 - b0) / gap:.2f}" if gap > 5 else "--"
        rows.append([LBL[c], f"{b0:.1f}", f"{b1:.1f}", f"{ai:.1f}", f"{o:.1f}", fmt_d(m1, l1, h1), fmt_d(m0, l0, h0), G])
        note(f"AI-B1 {c}: per-seed", np.round(d1, 1).tolist(), "tab_ai")
        note(f"AI-B1 {c}: mean [CI]", f"{m1:+.1f} [{l1:.1f}, {h1:.1f}]", "tab_ai")
        note(f"AI-B0 {c}: per-seed", np.round(d0, 1).tolist(), "tab_ai")
        note(f"AI-B0 {c}: mean [CI]", f"{m0:+.1f} [{l0:.1f}, {h0:.1f}]", "tab_ai")
        note(f"R_all B0/B1/AI/O {c}", f"{b0:.1f} / {b1:.1f} / {ai:.1f} / {o:.1f}", "tab_ai")
        note(f"oracle per-seed {c}", np.round(g(c, 'oracle').values, 1).tolist(), "tab_ai")
        note(f"AI per-seed {c}", np.round(df[(df.cond == c) & (df.pol == 'ai')].sort_values('seed').all4.values, 1).tolist(), "tab_ai")
        note(f"G_AI / G_B1 {c} (oracle-B0 gap {gap:.1f})", f"{G} / {Gb1}", "tab_ai")
        dO, mO, lO, hO = paired(df, c, "oracle", "hover")
        note(f"Oracle-B0 {c}: mean [CI] (n={len(dO)})", f"{mO:+.1f} [{lO:.1f}, {hO:.1f}]", "tab_ai")
        note(f"worst robot B0/B1/AI/O {c}",
             " / ".join(f"{g(c, p, 'worst').mean():.1f}" for p in ("hover", "centroid", "ai", "oracle")), "tab_ai")
        note(f"longest outage B0/B1/AI/O {c}",
             " / ".join(f"{g(c, p, 'outage').mean():.0f}" for p in ("hover", "centroid", "ai", "oracle")), "tab_ai")
    style.tex_table(str(OUT / "tab_ai.tex"),
                    ["Condition", "B0", "B1", "AI", "Oracle", "AI$-$B1", "AI$-$B0", "$G_{\\mathrm{AI}}$"],
                    rows, "@{}lrrrrccr@{}")

    # Table: ablation (seeds 1-3 of the full AI, paired)
    rows = []
    for c in ["hilly", "urban", "damaged30"]:
        a3 = df[(df.cond == c) & (df.pol == "ai") & (df.seed <= 3)].all4.mean()
        _, mo, lo_, ho = paired(df, c, "ai_offline", "ai")
        _, mn, ln, hn = paired(df, c, "ai_online", "ai")
        rows.append([LBL[c], f"{a3:.1f}", f"{g(c, 'ai_offline').mean():.1f}", f"{g(c, 'ai_online').mean():.1f}",
                     fmt_d(mo, lo_, ho), fmt_d(mn, ln, hn)])
        note(f"ablation {c}: AI(s1-3)/offline/online", rows[-1][1:4], "tab_ablation")
        note(f"ablation {c}: offline-AI, online-AI", rows[-1][4:], "tab_ablation")
        note(f"ablation {c}: flown AI/offline/online m",
             " / ".join(f"{g(c, p, 'flown').mean():.0f}" for p in ("ai", "ai_offline", "ai_online")), "tab_ablation")
    style.tex_table(str(OUT / "tab_ablation.tex"),
                    ["Condition", "AI", "Offline", "Online", "Offline$-$AI", "Online$-$AI"], rows, "@{}lrrrcc@{}")

    # Cost per arm
    rows = []
    for pol, lab in ARMS + [("ai_offline", "AI offline"), ("ai_online", "AI online")]:
        s = df[df.pol == pol]
        rows.append([lab, f"{len(s)}", f"{s.flown.mean():.0f}", f"{s.flown.median():.0f}", f"{s.mh_min.min():.1f}",
                     f"{(s.mh_lt18_s > 0).sum()}", f"{s.mh_lt18_s.sum() / len(s):.0f}", f"{(s.mh_down_s > 0).sum()}"])
        note(f"cost {pol}: runs, flown mean/median m, mh min dB, runs<18, s<18 per run, runs with mh down", rows[-1][1:], "tab_cost5")
    style.tex_table(str(OUT / "tab_cost5.tex"),
                    ["Arm", "Runs", "Flown (m)", "Median (m)", "Min.\\ SNR (dB)", "Runs $<\\gamma_{\\min}$",
                     "s $<\\gamma_{\\min}$/run", "Runs mh lost"], rows, "@{}lrrrrrrr@{}")
    for _, r in df[df.mh_down_s > 0].iterrows():
        note(f"midhaul down: {r.rid}", f"{r.mh_down_s} s, R_all {r.all4:.1f}", "per_run")

    # Threshold sensitivity: analyse.py recomputes readiness under each setting
    # (logs/g3_results_per_run.csv, written by scripts/mission/analyse.py)
    sens = pd.read_csv(M.REPO / "logs/g3_results_per_run.csv")
    sens["seed"] = sens.seed % 100
    sens = sens.rename(columns={"policy": "pol"})
    rows = []
    for c in COND:
        row = [LBL[c]]
        for a, b in (("centroid", "hover"), ("ai", "centroid"), ("ai", "hover")):
            for st in ("default", "strict", "loose", "ontime"):
                _, m, lo, hi = paired(sens, c, a, b, col=f"{st}_all4")
                note(f"sens {a}-{b} {c} {st}", f"{m:+.1f} [{lo:.1f}, {hi:.1f}]", "tab_sens5")
                if st in ("strict", "loose"):
                    row.append(f"{m:+.1f}" + ("$^{*}$" if (lo > 0 or hi < 0) else ""))
        rows.append(row)
    style.tex_table(str(OUT / "tab_sens5.tex"),
                    ["Condition"] + [f"{p} {s}" for p in ("B1$-$B0", "AI$-$B1", "AI$-$B0") for s in ("S", "L")],
                    rows, "@{}l" + "r" * 6 + "@{}")

    # Figure: R_all per arm and condition
    style.setup()
    fig, ax = plt.subplots(figsize=(7.16, 2.3))
    cols = {"hover": "#8c8c8c", "centroid": "#4C72B0", "ai": "#C44E52", "oracle": "#55A868"}
    w = 0.2
    for i, (pol, lab) in enumerate(ARMS):
        for j, c in enumerate(COND):
            v = g(c, pol)
            x = j + (i - 1.5) * w
            ax.bar(x, v.mean(), w * 0.9, color=cols[pol], label=lab if j == 0 else None)
            ax.plot(np.full(len(v), x), v.values, "o", ms=2.2, mfc="white", mec="black", mew=0.5)
    ax.set_xticks(range(len(COND)), [LBL[c] for c in COND])
    ax.set_ylabel("$R_{\\mathrm{all}}$ (%)")
    ax.set_ylim(0, 100)
    ax.legend(ncol=4, frameon=False, loc="upper right", fontsize=7)
    fig.tight_layout()
    fig.savefig(OUT / "fig1_rall_by_condition.pdf")

    for p in ("tab_main5.tex", "tab_ai.tex", "tab_ablation.tex", "tab_cost5.tex", "tab_sens5.tex"):
        f = OUT / p
        s = f.read_text()
        f.write_text(s.replace(s.splitlines()[0], "% generated by make_ai_results.py -- do not edit", 1))
    (OUT / "ai_results_numbers.txt").write_text("\n".join(NUM) + "\n")
    print("\n".join(NUM))


if __name__ == "__main__":
    main()
