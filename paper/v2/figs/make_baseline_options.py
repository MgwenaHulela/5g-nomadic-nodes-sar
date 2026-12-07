#!/usr/bin/env python3
"""Alternative baseline-only figures for the NOMS 2027 paper (18 Nov 2026). Read-only.
    python3 paper/v2/figs/make_baseline_options.py
Inputs : figs/ai_results_per_run.csv (B0/B1 rows only), robot_seconds.csv (export_data.py)
Output : figs/options/opt_{A..E}_*.pdf/.png
  A  paired difference B1-B0 with 95 % bootstrap CI per condition
  B  distribution of robots ready (0-4) per condition and arm
  C  per-robot readiness timelines, two example missions
  D  heatmap: share of not-ready seconds in which each service fails
  E  per-run midhaul minimum SNR vs team readiness
"""
import sys
from pathlib import Path
import numpy as np
import pandas as pd
from matplotlib.colors import ListedColormap
from matplotlib.patches import Patch

sys.path.insert(0, str(Path(__file__).resolve().parent))
import make_ai_results as R                                       # noqa: E402
from make_results import style, plt                               # noqa: E402

OUT = R.OUT / "options"
OUT.mkdir(exist_ok=True)
SEC = Path.home() / "Downloads/sar_results_final_20261117/robot_seconds.csv"
C0, C1 = "#eb6834", "#2a78d6"          # B0 hover = orange, B1 follow = blue
GREY, INK, MUTED = "#8c8b86", "#0b0b0b", "#52514e"
CONDC = dict(zip(R.COND, ["#2a78d6", "#eb6834", "#1baf7a", "#eda100", "#e87ba4", "#6250d6"]))
W1, W2 = 3.5, 7.16                     # IEEE column / page width (in)


def save(fig, name):
    fig.savefig(OUT / f"{name}.pdf")
    fig.savefig(OUT / f"{name}.png", dpi=220)
    plt.close(fig)
    print("ok", name)


def runs():
    df = pd.read_csv(R.OUT / "ai_results_per_run.csv")
    return df[df.pol.isin(["hover", "centroid"])]


def opt_A(df):
    fig, ax = plt.subplots(figsize=(W1, 2.3))
    rows = []
    for c in R.COND:
        h = df[(df.cond == c) & (df.pol == "hover")].set_index("seed").all4
        f = df[(df.cond == c) & (df.pol == "centroid")].set_index("seed").all4
        s = sorted(set(h.index) & set(f.index))
        d = (f[s] - h[s]).values
        lo, hi = R.boot(d)
        rows.append((c, d, d.mean(), lo, hi))
    for i, (c, d, m, lo, hi) in enumerate(rows[::-1]):
        est = lo > 0 or hi < 0
        col = C1 if est else GREY
        ax.plot([lo, hi], [i, i], color=col, lw=2, solid_capstyle="round")
        ax.plot(d, np.full(len(d), i) + np.linspace(-.18, .18, len(d)), "o", ms=2.5,
                mfc="white", mec=MUTED, mew=.6, zorder=2)
        ax.plot(m, i, "o", ms=6, color=col, mec="white", mew=1.2, zorder=3)
        ax.text(41, i, f"{m:+.1f}", va="center", ha="right", fontsize=6.5, color=INK)
        print(f"   A {c}: {m:+.1f} [{lo:.1f}, {hi:.1f}]")
    ax.axvline(0, color=INK, lw=.6)
    ax.set_yticks(range(len(rows)), [R.LBL[c] for c, *_ in rows[::-1]])
    ax.set_xlim(-45, 42)
    ax.set_xlabel("B1 $-$ B0, team readiness $R_{\\mathrm{all}}$ (pp)")
    ax.legend(handles=[plt.Line2D([], [], color=C1, lw=2, marker="o", label="established (CI excludes 0)"),
                       plt.Line2D([], [], color=GREY, lw=2, marker="o", label="not established"),
                       plt.Line2D([], [], ls="", marker="o", mfc="white", mec=MUTED, ms=3, label="paired seed")],
              frameon=False, fontsize=5.5, loc="lower left", bbox_to_anchor=(0, 1.0), ncol=3, handlelength=1.4)
    ax.grid(axis="x", color="#e6e5e0", lw=.5)
    ax.set_axisbelow(True)
    fig.subplots_adjust(left=.24, right=.97, bottom=.2, top=.88)
    save(fig, "opt_A_paired_difference")


def load_sec():
    use = ["condition", "arm", "seed", "valid", "t_s", "robot", "midhaul_snr_db", "ready"]
    parts = []
    for ch in pd.read_csv(SEC, usecols=use, chunksize=2_000_000):
        parts.append(ch[(ch.valid == 1) & ch.arm.isin(["B0", "B1"])])
    return pd.concat(parts)


def opt_B(sec):
    n = sec.groupby(["condition", "arm", "seed", "t_s"]).ready.sum().reset_index()
    cmap = ["#d03b3b", "#ec835a", "#c3c2b7", "#86b6ef", "#2a78d6"]   # 0..4 ready
    fig, ax = plt.subplots(figsize=(W1, 2.6))
    y, labels = 0, []
    for c in R.COND[::-1]:
        for arm in ("B1", "B0"):
            v = n[(n.condition == c) & (n.arm == arm)].ready
            share = np.array([(v == k).mean() * 100 for k in range(5)])
            left = 0
            for k in range(5):
                ax.barh(y, share[k], left=left, height=.78, color=cmap[k], edgecolor="white", lw=.6)
                left += share[k]
            labels.append((y, f"{R.LBL[c]}  {arm}" if arm == "B0" else f"{arm}"))
            y += 1
        y += .5
    ax.set_yticks([p for p, _ in labels], [l for _, l in labels], fontsize=6)
    ax.set_xlim(0, 100)
    ax.set_xlabel("Share of mission time (%)")
    ax.legend(handles=[Patch(color=cmap[k], label=f"{k}") for k in range(5)], title="Robots ready",
              title_fontsize=6, fontsize=6, frameon=False, ncol=5, loc="lower center",
              bbox_to_anchor=(.42, 1.0), handlelength=1, columnspacing=.8)
    fig.subplots_adjust(left=.27, right=.97, bottom=.15, top=.86)
    save(fig, "opt_B_robots_ready")


def opt_C(sec):
    seeds = sorted(sec.seed.unique())
    cases = [("forest", seeds[0], "Forest, seed 1: following helps"),
             ("hilly", seeds[3], "Hilly, seed 4: following loses the midhaul")]
    # choose the forest seed with the largest B1-B0 gain
    g = sec[sec.condition == "forest"].groupby(["arm", "seed"]).ready.mean().unstack(0)
    fs = (g.B1 - g.B0).idxmax()
    cases[0] = ("forest", fs, f"Forest, seed {seeds.index(fs) + 1}: following helps")
    robots = sorted(sec.robot.unique())
    fig, axes = plt.subplots(2, 2, figsize=(W2, 1.9), sharex=True, sharey=True)
    cm = ListedColormap(["#d03b3b", "#2a78d6"])
    for j, (c, s, title) in enumerate(cases):
        for i, arm in enumerate(("B0", "B1")):
            ax = axes[i, j]
            m = sec[(sec.condition == c) & (sec.seed == s) & (sec.arm == arm)].pivot_table(
                index="robot", columns="t_s", values="ready").reindex(robots)
            t = m.columns.values / 60
            ax.imshow(m.values, aspect="auto", cmap=cm, vmin=0, vmax=1, interpolation="nearest",
                      extent=[t[0], t[-1], len(robots) - .5, -.5])
            ax.set_yticks(range(len(robots)), [r.capitalize() for r in robots], fontsize=5.5)
            r = 100 * m.values.min(axis=0).mean()
            ax.text(1.005, .5, f"{arm}\n$R_{{\\mathrm{{all}}}}$={r:.0f}%", transform=ax.transAxes,
                    fontsize=6, va="center")
            if i == 0:
                ax.set_title(title, fontsize=7.5)
        axes[1, j].set_xlabel("Mission time (min)")
    fig.legend(handles=[Patch(color="#2a78d6", label="ready"), Patch(color="#d03b3b", label="not ready")],
               frameon=False, fontsize=6, ncol=2, loc="lower center", bbox_to_anchor=(.5, 0))
    fig.subplots_adjust(left=.06, right=.93, bottom=.27, top=.88, hspace=.12, wspace=.22)
    save(fig, "opt_C_timelines")


def opt_D():
    use = ["condition", "arm", "valid", "c2_delivery_pct", "c2_p95_ms", "telemetry_aoi_ms",
           "lidar_delivery_pct", "thermal_delivery_pct", "video_mbps", "video_frames_pct", "ready"]
    P = []
    for ch in pd.read_csv(SEC, usecols=use, chunksize=2_000_000):
        ch = ch[(ch.valid == 1) & ch.arm.isin(["B0", "B1"]) & (ch.ready == 0)]
        P.append(pd.DataFrame({"cond": ch.condition,
                               "C2": ~((ch.c2_delivery_pct >= 99.9) & (ch.c2_p95_ms <= 50)),
                               "Telemetry": ~(ch.telemetry_aoi_ms <= 1000),
                               "Sensors": ~((ch.lidar_delivery_pct >= 95) & (ch.thermal_delivery_pct >= 95)),
                               "Video": ~((ch.video_mbps >= 0.48) & (ch.video_frames_pct >= 95))}))
    d = pd.concat(P)
    d["Video only"] = d.Video & ~d.C2 & ~d.Telemetry & ~d.Sensors
    cols = ["C2", "Telemetry", "Sensors", "Video", "Video only"]
    g = d.groupby("cond")[cols].mean().mul(100).reindex(R.COND)
    g.loc["All"] = d[cols].mean() * 100
    fig, ax = plt.subplots(figsize=(W1, 2.3))
    ax.imshow(g.values, cmap="Blues", vmin=0, vmax=100, aspect="auto")
    for (i, j), v in np.ndenumerate(g.values):
        ax.text(j, i, f"{v:.0f}", ha="center", va="center", fontsize=6.5,
                color="white" if v > 60 else INK)
    ax.set_xticks(range(len(cols)), cols, fontsize=6.5)
    ax.set_yticks(range(len(g)), [R.LBL.get(c, c) for c in g.index], fontsize=6.5)
    ax.axhline(len(g) - 1.5, color="white", lw=2)
    ax.tick_params(length=0)
    for s in ax.spines.values():
        s.set_visible(False)
    ax.xaxis.tick_top()
    ax.set_xlabel("Share (%) of not-ready robot-seconds in which the service fails", fontsize=6.5)
    fig.subplots_adjust(left=.22, right=.98, bottom=.1, top=.9)
    save(fig, "opt_D_service_heatmap")


def opt_E(df):
    fig, ax = plt.subplots(figsize=(W1, 2.3))
    for pol, mk, lab in (("hover", "s", "B0 hover"), ("centroid", "o", "B1 follow")):
        for c in R.COND:
            s = df[(df.pol == pol) & (df.cond == c)]
            ax.scatter(s.mh_min, s.all4, marker=mk, s=16, color=CONDC[c] if pol == "centroid" else "white",
                       edgecolor=CONDC[c], lw=.9, zorder=3)
    ax.axvline(18, color=INK, lw=.6, ls="--")
    ax.text(17.3, 3, "18 dB", fontsize=6, ha="right")
    ax.set_xlabel("Lowest midhaul SNR in the mission (dB)")
    ax.set_ylabel("$R_{\\mathrm{all}}$ (%)")
    ax.set_ylim(0, 100)
    h = [Patch(color=CONDC[c], label=R.LBL[c]) for c in R.COND]
    h += [plt.Line2D([], [], ls="", marker="s", mfc="white", mec=MUTED, label="B0 hover"),
          plt.Line2D([], [], ls="", marker="o", color=MUTED, label="B1 follow")]
    ax.legend(handles=h, frameon=False, fontsize=5.5, ncol=1, loc="center left", bbox_to_anchor=(1, .5))
    ax.grid(color="#e6e5e0", lw=.5)
    ax.set_axisbelow(True)
    fig.subplots_adjust(left=.14, right=.72, bottom=.18, top=.96)
    save(fig, "opt_E_midhaul_vs_readiness")


def main():
    style.setup()
    df = runs()
    opt_A(df)
    opt_E(df)
    sec = load_sec()
    opt_B(sec)
    opt_C(sec)
    opt_D()


if __name__ == "__main__":
    main()
