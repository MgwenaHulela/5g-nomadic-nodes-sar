#!/usr/bin/env python3
"""Extra figures for the standalone AI report (17 Nov 2026). Read-only.
Run from the repo root after make_ai_results.py:
    python3 paper/v2/figs/make_ai_report_figs.py
Inputs: figs/ai_results_per_run.csv, scripts/ai/model_eval_*.json
Outputs: fig_ai_paired.pdf, fig_ai_ablation.pdf, fig_ai_model.pdf, fig_ai_cost.pdf
"""
import json
import sys
from pathlib import Path

import numpy as np
import pandas as pd

sys.path.insert(0, str(Path(__file__).resolve().parent))
import make_ai_results as R                                       # noqa: E402
from make_results import style, plt, REPO                         # noqa: E402

OUT = R.OUT
COL = {"hover": "#8c8c8c", "centroid": "#4C72B0", "ai": "#C44E52", "oracle": "#55A868",
       "ai_offline": "#DD8452", "ai_online": "#8172B3"}
LAB = {"hover": "B0 hover", "centroid": "B1 follow", "ai": "AI", "oracle": "Oracle",
       "ai_offline": "AI offline-only", "ai_online": "AI online-only"}


def main():
    style.setup()
    df = pd.read_csv(OUT / "ai_results_per_run.csv")
    C, L = R.COND, R.LBL

    # 1. paired differences per seed with bootstrap CI
    fig, axs = plt.subplots(1, 2, figsize=(7.16, 2.4), sharey=True)
    for ax, (b, t) in zip(axs, (("centroid", "AI $-$ B1 (primary)"), ("hover", "AI $-$ B0"))):
        for j, c in enumerate(C):
            d, m, lo, hi = R.paired(df, c, "ai", b)
            sig = lo > 0 or hi < 0
            ax.plot(np.full(len(d), j) + np.linspace(-.12, .12, len(d)), d, "o", ms=3, mfc="white", mec="#555", mew=.6)
            ax.errorbar(j + .25, m, yerr=[[m - lo], [hi - m]], fmt="D", ms=4, capsize=2,
                        color=COL["ai"] if sig else "#999")
        ax.axhline(0, color="black", lw=.6)
        ax.set_xticks(range(len(C)), [L[c] for c in C], rotation=25, ha="right")
        ax.set_title(t, fontsize=8)
    axs[0].set_ylabel("Paired $\\Delta R_{\\mathrm{all}}$ (pp)")
    fig.tight_layout()
    fig.savefig(OUT / "fig_ai_paired.pdf")

    # 2. ablation (seeds 1-3)
    conds = ["hilly", "urban", "damaged30"]
    pols = ["ai", "ai_offline", "ai_online"]
    fig, ax = plt.subplots(figsize=(3.5, 2.2))
    w = .26
    for i, p in enumerate(pols):
        for j, c in enumerate(conds):
            v = df[(df.cond == c) & (df.pol == p) & (df.seed <= 3)].all4
            x = j + (i - 1) * w
            ax.bar(x, v.mean(), w * .9, color=COL[p], label=LAB[p] if j == 0 else None)
            ax.plot(np.full(len(v), x), v, "o", ms=2.2, mfc="white", mec="black", mew=.5)
    ax.set_xticks(range(3), [L[c] for c in conds])
    ax.set_ylabel("$R_{\\mathrm{all}}$ (%)")
    ax.set_ylim(0, 100)
    ax.legend(frameon=False, fontsize=6.5, loc="upper right")
    fig.tight_layout()
    fig.savefig(OUT / "fig_ai_ablation.pdf")

    # 3. held-out terrain prediction: model vs persistence
    m19 = json.load(open(REPO / "scripts/ai/model_eval_v3_19feat_20261116.json"))["terrains"]
    m22 = json.load(open(REPO / "scripts/ai/model_eval_v3_20261116.json"))["terrains"]
    ter = ["sar_g3_rural", "sar_g3_hilly", "sar_g3_urban", "sar_g3_urban_dmg", "sar_g3_forest"]
    tl = ["Rural", "Hilly", "Urban", "Damaged", "Forest"]
    fig, axs = plt.subplots(1, 2, figsize=(7.16, 2.3))
    x = np.arange(len(ter))
    axs[0].bar(x - .2, [m22[t]["persistence"]["auc"] for t in ter], .4, color="#bbbbbb", label="Persistence")
    axs[0].bar(x + .2, [m19[t]["auc"] for t in ter], .4, color=COL["ai"], label="Model")
    axs[0].plot(x + .2, [m19[t]["auc_ready_now"] for t in ter], "k_", ms=10, mew=1.5, label="Model, ready-now subset")
    axs[0].set_ylim(.4, 1)
    axs[0].set_ylabel("AUC (held-out terrain)")
    axs[1].bar(x - .2, [m22[t]["persistence"]["brier"] for t in ter], .4, color="#bbbbbb")
    axs[1].bar(x + .2, [m19[t]["brier"] for t in ter], .4, color=COL["ai"])
    axs[1].set_ylabel("Brier score (lower is better)")
    for ax in axs:
        ax.set_xticks(x, tl)
    axs[0].legend(frameon=False, fontsize=6, ncol=3, loc="lower center", bbox_to_anchor=(0.5, 1.0))
    fig.tight_layout()
    fig.savefig(OUT / "fig_ai_model.pdf")

    # 4. cost vs readiness per run, one panel per condition
    fig, axs = plt.subplots(1, 6, figsize=(7.16, 2.0), sharey=False)
    for ax, c in zip(axs, C):
        for p in ("hover", "centroid", "ai", "oracle"):
            s = df[(df.cond == c) & (df.pol == p)]
            ax.plot(s.flown / 1000, s.all4, "o", ms=3, color=COL[p], label=LAB[p], alpha=.85)
        ax.set_title(L[c], fontsize=7)
        ax.set_xlabel("Flown (km)", fontsize=7)
        ax.tick_params(labelsize=6)
    axs[0].set_ylabel("$R_{\\mathrm{all}}$ (%)")
    axs[-1].legend(frameon=False, fontsize=5.5, loc="best")
    fig.tight_layout()
    fig.savefig(OUT / "fig_ai_cost.pdf")
    print("ok")


if __name__ == "__main__":
    main()
