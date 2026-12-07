#!/usr/bin/env python3
"""Figures for TNSM draft 3 (paper/journal/tnsm_v3/figures/*.pdf) from the j1 results.

readiness.pdf       R_all per condition, B0/B1/B2/AI-Offline/AI-Full
effects.pdf         AI-Full - B2 paired effect, bootstrap CI, Holm result marked
generalisation.pdf  B2, AI-Offline, AI-Full, AI-LOWO, map-aware reference (6 conditions)
rubble.pdf          R_all vs additional rubble loss
(Fig. 7 dropped 1 Dec; its content is in Table IX)
Colours: fixed categorical order, one colour per policy in every figure.
"""
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd

ROOT = Path(__file__).resolve().parents[2]
RES = ROOT / "paper/journal/results"
OUT = ROOT / "paper/journal/tnsm_v3/figures"
OUT.mkdir(parents=True, exist_ok=True)

d = pd.read_csv(RES / "journal_per_run.csv")
d = d[(d.verdict == "OK") & (~d.excluded) & (~d.uav_crash)]
c = pd.read_csv(RES / "journal_contrasts.csv")
h = pd.read_csv(RES / "journal_holm_primary.csv")

# policy -> (label, colour); fixed across all figures
POL = {"ai": ("AI-Full", "#257de0"), "centroid_mh": ("B2", "#f47230"),
       "ai_offline": ("AI-Offline", "#00b894"), "centroid": ("B1", "#f2a600"),
       "ai_lowo": ("AI-LOWO", "#ee7fac"), "oracle": ("Map-aware ref.", "#008a17"),
       "hover": ("B0", "#6a4ce2")}   # A3 (2 Dec): categorical slot 7
HATCH = {"centroid": "//", "centroid_mh": "", "ai_offline": "..", "ai": "", "ai_lowo": "xx", "oracle": "\\\\", "hover": "--"}
COND = {"rural": "Rural", "urban": "Urban", "forest": "Forest", "hilly": "Hilly",
        "damaged0": "D0", "damaged10": "D10", "damaged20": "D20", "damaged30": "D30"}
INK, MUTED, GRID = "#1f1f1f", "#5f5f5f", "#e4e4e4"

plt.rcParams.update({"font.family": "serif", "font.size": 8, "axes.edgecolor": MUTED,
                     "axes.labelcolor": INK, "xtick.color": MUTED, "ytick.color": MUTED,
                     "axes.spines.top": False, "axes.spines.right": False,
                     "legend.frameon": False, "pdf.fonttype": 42})


def mean(cond, pol, col="duty_all_pct"):
    return d[(d.cond == cond) & (d.pol == pol)][col].mean()


def grid(ax, axis="y"):
    ax.grid(axis=axis, color=GRID, lw=0.6)
    ax.set_axisbelow(True)


def bars(conds, pols, fname, width_in):
    fig, ax = plt.subplots(figsize=(width_in, 2.3))
    n = len(pols)
    w = 0.8 / n
    x = np.arange(len(conds))
    for j, p in enumerate(pols):
        lab, col = POL[p]
        ax.bar(x + (j - (n - 1) / 2) * w, [mean(k, p) for k in conds], w, color=col,
               edgecolor="white", linewidth=0.8, hatch=HATCH[p], label=lab)
    plt.rcParams["hatch.color"] = "white"
    ax.set_xticks(x, [COND[k] for k in conds])
    ax.set_ylabel(r"All-robot duty readiness $R_{\mathrm{all}}$ (%)")
    ax.set_ylim(0, 100)
    grid(ax)
    ax.legend(ncol=n, loc="upper center", bbox_to_anchor=(0.5, 1.13), fontsize=7.5,
              handlelength=1.4, columnspacing=1.2)
    fig.tight_layout()
    fig.savefig(OUT / fname)
    plt.close(fig)


plt.rcParams["hatch.linewidth"] = 0.5
plt.rcParams["hatch.color"] = "white"
bars(list(COND), ["hover", "centroid", "centroid_mh", "ai_offline", "ai"], "readiness.pdf", 7.0)
bars(["rural", "urban", "forest", "hilly", "damaged0", "damaged30"],
     ["centroid_mh", "ai_offline", "ai", "ai_lowo", "oracle"], "generalisation.pdf", 7.0)

# effects: forest plot of the primary contrast
fig, ax = plt.subplots(figsize=(3.4, 2.7))
conds = list(COND)
for i, k in enumerate(conds):
    r = c[(c.cond == k) & (c.contrast == "AI-Full - B2") & (c.metric == "R_all duty (%)")].iloc[0]
    ph = h[(h.family == "primary") & (h.cond == k)].p_holm.iloc[0]
    y = len(conds) - 1 - i
    ax.plot([r.ci_lo, r.ci_hi], [y, y], color=POL["ai"][1], lw=1.6, solid_capstyle="round")
    ax.plot(r.mean_diff, y, "o", ms=6, mfc=POL["ai"][1] if ph < 0.05 else "white",
            mec=POL["ai"][1], mew=1.4, zorder=3)
    ax.text(1.02, y, f"{ph:.3f}", va="center", ha="left", fontsize=7, color=MUTED,
            transform=ax.get_yaxis_transform())
ax.axvline(0, color=MUTED, lw=0.8, ls="--")
ax.set_yticks(range(len(conds)), [COND[k] for k in reversed(conds)])
ax.set_xlim(-10, 50)
ax.text(1.02, len(conds) - 0.35, "$p_H$", ha="left", fontsize=7, color=MUTED, transform=ax.get_yaxis_transform())
ax.set_xlabel("AI-Full minus B2 (percentage points)")
grid(ax, "x")
ax.plot([], [], "o", mfc=POL["ai"][1], mec=POL["ai"][1], label="Holm $p<0.05$")
ax.plot([], [], "o", mfc="white", mec=POL["ai"][1], label="not significant after Holm")
ax.legend(loc="upper center", bbox_to_anchor=(0.42, 1.16), ncol=2, fontsize=6.5, handletextpad=0.3)
fig.tight_layout()
fig.savefig(OUT / "effects.pdf")
plt.close(fig)

# rubble sweep
fig, ax = plt.subplots(figsize=(3.4, 2.3))
lv = [0, 10, 20, 30]
MK = {"hover": "v", "centroid": "s", "centroid_mh": "D", "ai_offline": "^", "ai": "o"}
for p in ["hover", "centroid", "centroid_mh", "ai_offline", "ai"]:
    lab, col = POL[p]
    ax.plot(lv, [mean(f"damaged{l}", p) for l in lv], marker=MK[p], ms=5, lw=1.6, color=col,
            mec="white", mew=0.8, label=lab)
ax.set_xticks(lv)
ax.set_xlabel("Additional rubble loss $L_{\\mathrm{rub}}$ (dB)")
ax.set_ylabel("$R_{\\mathrm{all}}$ (%)")
grid(ax)
ax.legend(fontsize=7)
fig.tight_layout()
fig.savefig(OUT / "rubble.pdf")
plt.close(fig)

print("figures written to", OUT)
