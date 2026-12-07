#!/usr/bin/env python3
"""Baseline-only figures for the NOMS 2027 conference paper (18 Nov 2026). Read-only.
Run from anywhere after make_ai_results.py:
    python3 paper/v2/figs/make_baseline_figs.py
Inputs : figs/ai_results_per_run.csv (valid runs only, from make_ai_results.py)
         ~/Downloads/sar_results_final_20261117/robot_seconds.csv (export_data.py)
Output : figs/fig_baseline.pdf
  (a) R_all per paired seed, B0 hover vs B1 centroid following, per condition
  (b) hilly seed 4: midhaul SNR and robots ready per second, B0 vs B1
"""
import sys
from pathlib import Path

import numpy as np
import pandas as pd

sys.path.insert(0, str(Path(__file__).resolve().parent))
import make_ai_results as R                                       # noqa: E402
from make_results import style, plt                               # noqa: E402

OUT = R.OUT
SEC = Path.home() / "Downloads/sar_results_final_20261117/robot_seconds.csv"
C0, C1 = "#8c8c8c", "#4C72B0"


def main():
    style.setup()
    df = pd.read_csv(OUT / "ai_results_per_run.csv")
    fig = plt.figure(figsize=(7.16, 2.3))
    gs = fig.add_gridspec(2, 2, width_ratios=[1.55, 1], height_ratios=[1.3, 1], hspace=.12)
    a = fig.add_subplot(gs[:, 0])
    b = fig.add_subplot(gs[0, 1])
    b2 = fig.add_subplot(gs[1, 1], sharex=b)

    for j, c in enumerate(R.COND):
        h = df[(df.cond == c) & (df.pol == "hover")].set_index("seed").all4
        f = df[(df.cond == c) & (df.pol == "centroid")].set_index("seed").all4
        s = sorted(set(h.index) & set(f.index))
        a.bar(j - .18, h[s].mean(), .34, color=C0, alpha=.45, label="B0 hover" if j == 0 else None)
        a.bar(j + .18, f[s].mean(), .34, color=C1, alpha=.45, label="B1 follow" if j == 0 else None)
        for k in s:
            a.plot([j - .18, j + .18], [h[k], f[k]], "-", color="#555", lw=.5)
        a.plot(np.full(len(s), j - .18), h[s], "o", ms=2.6, color=C0)
        a.plot(np.full(len(s), j + .18), f[s], "o", ms=2.6, color=C1)
    a.set_xticks(range(len(R.COND)), [R.LBL[c] for c in R.COND], rotation=20, ha="right")
    a.set_ylabel("$R_{\\mathrm{all}}$ (%)")
    a.set_ylim(0, 100)
    a.legend(frameon=False, fontsize=6.5, loc="upper right")
    a.set_title("(a) Team readiness, lines join paired seeds", fontsize=7.5)

    use = ["run_id", "condition", "arm", "seed", "valid", "t_s", "robot", "midhaul_snr_db", "ready"]
    parts = []
    for ch in pd.read_csv(SEC, usecols=use, chunksize=2_000_000):
        parts.append(ch[(ch.condition == "hilly") & (ch.valid == 1) & ch.arm.isin(["B0", "B1"])])
    hs = pd.concat(parts)
    seed4 = sorted(hs.seed.unique())[3]
    for arm, col in (("B0", C0), ("B1", C1)):
        s = hs[(hs.seed == seed4) & (hs.arm == arm)]
        snr = s.groupby("t_s").midhaul_snr_db.first().rolling(10, min_periods=1).mean()
        rdy = s.groupby("t_s").ready.sum()
        lab = "B0 hover" if arm == "B0" else "B1 follow"
        b.plot(snr.index / 60, snr.values, "-", color=col, lw=.9, label=lab)
        b2.step(rdy.index / 60, rdy.values, where="post", color=col, lw=.9)
    b.axhline(18, color="black", lw=.5, ls="--")
    b.text(19.8, 19.5, "18 dB", fontsize=5.5, ha="right")
    b.set_ylabel("Midhaul\nSNR (dB)", fontsize=7)
    b.set_ylim(-8, 52)
    b.tick_params(labelbottom=False)
    b.legend(frameon=False, fontsize=5.5, loc="upper right", ncol=2)
    b.set_title("(b) Hilly, seed 4: midhaul and robots ready", fontsize=7.5)
    b2.set_ylabel("Robots\nready", fontsize=7)
    b2.set_ylim(-0.3, 4.3)
    b2.set_yticks([0, 2, 4])
    b2.set_xlabel("Mission time (min)")
    fig.subplots_adjust(left=.07, right=.99, bottom=.25, top=.9, wspace=.28)
    fig.savefig(OUT / "fig_baseline.pdf")
    print("ok", OUT / "fig_baseline.pdf", "seed", seed4)


if __name__ == "__main__":
    main()
