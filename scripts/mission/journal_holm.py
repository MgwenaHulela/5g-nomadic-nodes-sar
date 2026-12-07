#!/usr/bin/env python3
"""Primary-family test for the journal (TNSM): AI-Full - B2 in R_all (duty), per condition.

Exact two-sided paired sign-flip permutation test over the seed-level
differences (all 2^n sign patterns), Holm step-down over the 8 conditions,
and the paired effect size d_z = mean / sd of the differences.
Also runs the same procedure for critical readiness as a secondary family,
and (2 Dec, amendment A3) for AI-Full - B0 hover in R_all (duty) as a
supplementary family; the primary family is unchanged.

Input : paper/journal/results/journal_per_run.csv (valid j1 runs only)
Output: paper/journal/results/journal_holm_primary.csv
"""
import itertools
from pathlib import Path

import numpy as np
import pandas as pd

ROOT = Path(__file__).resolve().parents[2]
RES = ROOT / "paper/journal/results"
CONDS = ["forest", "hilly", "urban", "rural", "damaged0", "damaged10", "damaged20", "damaged30"]


def signflip_p(diff):
    diff = np.asarray(diff, float)
    obs = abs(diff.mean())
    signs = np.array(list(itertools.product([1, -1], repeat=len(diff))))
    null = np.abs((signs * diff).mean(axis=1))
    return float((null >= obs - 1e-12).mean())


def holm(p):
    p = np.asarray(p, float)
    order = np.argsort(p)
    m = len(p)
    adj = np.empty(m)
    running = 0.0
    for k, i in enumerate(order):
        running = max(running, min(1.0, (m - k) * p[i]))
        adj[i] = running
    return adj


def family(d, metric, family_name, base="centroid_mh"):
    rows = []
    for c in CONDS:
        a = d[(d.cond == c) & (d.pol == "ai")].set_index("seed")[metric]
        b = d[(d.cond == c) & (d.pol == base)].set_index("seed")[metric]
        seeds = a.index.intersection(b.index)
        diff = (a[seeds] - b[seeds]).values
        sd = diff.std(ddof=1)
        rows.append({"family": family_name, "cond": c, "metric": metric, "base": base, "n_pairs": len(diff),
                     "mean_diff": round(diff.mean(), 2), "sd_diff": round(sd, 2),
                     "d_z": round(diff.mean() / sd, 2) if sd > 0 else np.nan,
                     "n_positive": int((diff > 0).sum()),
                     "p_signflip": signflip_p(diff)})
    out = pd.DataFrame(rows)
    out["p_holm"] = holm(out.p_signflip)
    out["holm_sig_0.05"] = out.p_holm < 0.05
    return out


def main():
    d = pd.read_csv(RES / "journal_per_run.csv")
    d = d[(d.verdict == "OK") & (~d.excluded) & (~d.uav_crash)]
    out = pd.concat([family(d, "duty_all_pct", "primary"),
                     family(d, "crit_all_pct", "secondary_critical"),
                     family(d, "duty_all_pct", "supp_vs_B0", base="hover")])
    out["p_signflip"] = out.p_signflip.round(5)
    out["p_holm"] = out.p_holm.round(5)
    out.to_csv(RES / "journal_holm_primary.csv", index=False)
    print(out.to_string(index=False))


if __name__ == "__main__":
    main()
