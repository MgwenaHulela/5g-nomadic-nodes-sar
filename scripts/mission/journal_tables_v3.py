#!/usr/bin/env python3
"""Generate paper/journal/tnsm_v3/tables.tex from the j1 result files (one decimal)."""
from pathlib import Path
import pandas as pd
R = Path(__file__).resolve().parents[2] / "paper/journal/results"
OUT = R.parent / "tnsm_v3/tables.tex"
d = pd.read_csv(R / "journal_per_run.csv")
d = d[(d.verdict == "OK") & (~d.excluded) & (~d.uav_crash)]
c = pd.read_csv(R / "journal_contrasts.csv")
h = pd.read_csv(R / "journal_holm_primary.csv")
t = pd.read_csv(R / "journal_traditional_summary.csv")
NAME = {"rural": "Rural", "urban": "Urban", "forest": "Forest", "hilly": "Hilly",
        "damaged0": "D0", "damaged10": "D10", "damaged20": "D20", "damaged30": "D30"}
ORDER = list(NAME)
m = lambda cond, pol, col="duty_all_pct": d[(d.cond == cond) & (d.pol == pol)][col].mean()
f = lambda x: (f"{x:.2f}" if 0 < abs(x) < 0.05 else f"{x:.1f}").replace("-", "$-$")
s = lambda x: ("+" if x >= 0 else "") + f(x)
def con(cond, name, metric="R_all duty (%)"):
    r = c[(c.cond == cond) & (c.contrast == name) & (c.metric == metric)].iloc[0]
    return r.mean_diff, r.ci_lo, r.ci_hi
L = [r"\newcommand{\PrimaryRows}{%"]
for k in ORDER:
    md, lo, hi = con(k, "AI-Full - B2")
    hr = h[(h.family == "primary") & (h.cond == k)].iloc[0]
    L.append(f"{NAME[k]} & {f(m(k,'centroid_mh'))} & {f(m(k,'ai'))} & {s(md)} & [{f(lo)}, {f(hi)}] & {int(hr.n_positive)}/10 & {hr.d_z:.2f} & {hr.p_holm:.3f} \\\\")
L.append("}")
L.append(r"\newcommand{\KpiRows}{%")
for k in ["rural", "urban", "forest", "hilly", "damaged30"]:
    for pol, pn in [("centroid_mh", "B2"), ("ai", "AI-Full")]:
        r = t[(t.condition == k) & (t.policy == pol)].iloc[0]
        L.append(f"{NAME[k]} & {pn} & {f(r.connected_pct)} & {f(r.c2_delivery_pct)} & {f(r.c2_latency_p95_ms)} & {r.ul_throughput_mbps:.2f} & {f(m(k,pol,'crit_all_pct'))} \\\\")
L.append("}")
L.append(r"\newcommand{\MobilityRows}{%")
for k in ORDER:
    md, _, _ = con(k, "AI-Full - B2")
    extra = m(k,'ai','flown_m') - m(k,'centroid_mh','flown_m')
    L.append(f"{NAME[k]} & {m(k,'centroid_mh','flown_m'):.0f} & {m(k,'ai_offline','flown_m'):.0f} & {m(k,'ai','flown_m'):.0f} & {s(extra).replace('.0','') if False else ('+' if extra>=0 else '$-$')+f'{abs(extra):.0f}'} & {s(md)} & {f(m(k,'centroid_mh','f1_s_down'))} & {f(m(k,'ai','f1_s_down'))} \\\\")
L.append("}")
# amendment A3 (2 Dec): B0 hover, same seeds; AI-Full - B0 Holm family (supp_vs_B0)
L.append(r"\newcommand{\BzeroRows}{%")
for k in ORDER:
    md, lo, hi = con(k, "AI-Full - B0")
    mb, _, _ = con(k, "B2 - B0")
    hr = h[(h.family == "supp_vs_B0") & (h.cond == k)].iloc[0]
    L.append(f"{NAME[k]} & {f(m(k,'hover'))} & {f(m(k,'centroid_mh'))} & {f(m(k,'ai'))} & {s(mb)} & {s(md)} & [{f(lo)}, {f(hi)}] & {int(hr.n_positive)}/{int(hr.n_pairs)} & {hr.p_holm:.3f} \\\\")
L.append("}")
L.append(r"\newcommand{\OracleRows}{%")
for k in ["rural", "urban", "forest", "hilly", "damaged0", "damaged30"]:
    md, lo, hi = con(k, "Oracle - AI-Full")
    L.append(f"{NAME[k]} & {f(m(k,'oracle'))} & {f(m(k,'ai_offline'))} & {f(m(k,'ai'))} & {s(md)} & [{f(lo)}, {f(hi)}] \\\\")
L.append("}")
OUT.write_text("\n".join(L) + "\n")
print(OUT.read_text())
