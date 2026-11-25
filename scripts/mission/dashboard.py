#!/usr/bin/env python3
"""Campaign dashboard: writes logs/dashboard.html (auto-refresh) from the queue
and the run logs. Read-only: it never touches a run, a queue file or a log.

    python3 scripts/mission/dashboard.py            # once
    python3 scripts/mission/dashboard.py --loop 60  # every 60 s (run detached)

Sections: stacks and queue, health guards, results per condition and arm
(valid v3 runs only), per-robot metrics per run, validity checks, and a live
view of the runs in flight (last 60 s, per robot).
"""
import argparse
import glob
import html
import json
import os
import time
from datetime import datetime
from pathlib import Path

import numpy as np
import pandas as pd

REPO = Path(__file__).resolve().parents[2]
Q = Path.home() / "sar_queue"
OUT = REPO / "logs" / "dashboard.html"
STACKS = ["s1", "s2"]
R = ["alpha", "bravo", "charlie", "delta"]
VERSION = os.environ.get("ANALYSE_VERSION", "v3")
MIN_DUR = 1200
COND_ORDER = ["rural", "hilly", "urban", "damaged0", "damaged10", "damaged20", "damaged30", "forest"]


def excluded():
    p = REPO / "scripts" / "mission" / "excluded_runs.txt"
    try:
        return {l.strip() for l in open(p) if l.strip() and not l.startswith("#")}
    except OSError:
        return set()


def esc(x):
    return html.escape(str(x))


def ready_series(m, r):
    return m[f"{r}_duty_ready"].fillna(0).astype(bool)


def longest_run(b):
    best = cur = 0
    for v in b:
        cur = cur + 1 if v else 0
        best = max(best, cur)
    return best


def per_robot(m):
    rows = []
    for r in R:
        g = lambda k: m[f"{r}_{k}"] if f"{r}_{k}" in m else pd.Series(dtype=float)
        rd = ready_series(m, r)
        rows.append(dict(robot=r, ready=100 * rd.mean(),
                         c2_deliv=g("c2_dl_deliv_pct").median(), c2_p95=g("c2_dl_p95_ms").median(),
                         aoi=g("telem_aoi_ms").median(), lidar=g("lidar_deliv_pct").median(),
                         thermal=g("thermal_deliv_pct").median(), video=g("vid_mbps").median(),
                         frames=g("vid_frames_pct").median(), vlat=g("vid_latency_ms").median(),
                         insync=100 * (g("mac_in_sync") == 1).mean(), outage=longest_run(~rd)))
    return rows


def load_runs():
    excl = excluded()
    runs = []
    for s in STACKS:
        for js in glob.glob(str(REPO / "logs" / "stacks" / s / "mission_g3_*.json")):
            try:
                meta = json.load(open(js))
            except Exception:                                     # noqa: BLE001
                continue
            rid = meta.get("run_id", "")
            if f"_{VERSION}_" not in rid:
                continue
            csvp = js[:-5] + ".csv"
            try:
                m = pd.read_csv(csvp, low_memory=False)
            except Exception:                                     # noqa: BLE001
                continue
            done = len(m) - 1 >= 0.9 * meta.get("duration_s", MIN_DUR)
            runs.append(dict(stack=s, rid=rid, meta=meta, m=m, done=done, excluded=rid in excl,
                             mtime=os.path.getmtime(csvp)))
    return runs


def validity(run):
    s, rid, m = run["stack"], run["rid"], run["m"][run["m"].t_s >= 20]
    th = sum(int((m[f"{r}_thermal_deliv_pct"] > 100).sum()) for r in R)
    try:
        u = pd.read_csv(REPO / "logs" / "stacks" / s / f"ulcap_{rid}.csv")
        floor = 100 * (u.cap_kbit <= 50).mean()
    except Exception:                                             # noqa: BLE001
        floor = float("nan")
    try:
        tb = open(REPO / "logs" / "stacks" / s / "g3runs" / rid / "ch_bridge.log").read().count("Traceback")
    except OSError:
        tb = None
    c2 = np.nanmedian([m[f"{r}_c2_p50_ms"].median() for r in R])
    return dict(mh_up=100 * m.mh_up.mean(), grounded=100 * (m.uav_agl < 5).mean(), th100=th,
                capfloor=floor, tracebacks=tb, c2rtt=c2)


def cell(v, fmt="{:.1f}", good=None, bad=None, hib=True):
    if v is None or (isinstance(v, float) and np.isnan(v)):
        return "<td class=na>–</td>"
    cls = ""
    if good is not None and bad is not None:
        if (v >= good) if hib else (v <= good):
            cls = "good"
        elif (v <= bad) if hib else (v >= bad):
            cls = "bad"
        else:
            cls = "mid"
    return f"<td class='{cls}'>{fmt.format(v)}</td>"


def queue_section():
    out = []
    groups = {"10": "Baseline seeds 1–3", "20": "Exploration top-up", "25": "Exploration (rest)",
              "27": "Exploration (extra)", "30": "AI seeds 1–3", "40": "Baseline seeds 4–5",
              "50": "AI seeds 4–5", "70": "Ablation"}
    pend = sorted(os.listdir(Q / "main" / "pending")) if (Q / "main" / "pending").exists() else []
    done = os.listdir(Q / "main" / "done") if (Q / "main" / "done").exists() else []
    fail = os.listdir(Q / "main" / "failed") if (Q / "main" / "failed").exists() else []
    running = sorted(os.listdir(Q / "main" / "running")) if (Q / "main" / "running").exists() else []
    cnt = {}
    for f in pend:
        cnt.setdefault(f[:2], [0, 0, 0])[0] += 1
    for f in done:
        cnt.setdefault(f.split("_", 1)[1][:2], [0, 0, 0])[1] += 1
    for f in fail:
        cnt.setdefault(f.split("_", 1)[1][:2], [0, 0, 0])[2] += 1
    out.append("<table><tr><th>Priority group</th><th>Pending</th><th>Done</th><th>Failed</th></tr>")
    for k in sorted(cnt):
        p, d, f = cnt[k]
        out.append(f"<tr><td>{esc(groups.get(k, k))}</td><td>{p}</td><td>{d}</td>"
                   f"<td class='{'bad' if f else ''}'>{f}</td></tr>")
    out.append("</table>")
    n_left = len(pend) + len(running)
    eta = datetime.fromtimestamp(time.time() + n_left * 23.5 * 60 / 2).strftime("%a %H:%M")
    return "\n".join(out), running, n_left, eta, len(fail)


def stacks_section(running):
    out = ["<table><tr><th>Stack</th><th>Job</th><th>Last worker events</th></tr>"]
    for s in STACKS:
        job = next((j for j in running if j.startswith(s + "_")), None)
        try:
            lines = open(Q / f"worker_{s}.log").read().splitlines()[-3:]
        except OSError:
            lines = []
        ev = "<br>".join(esc(l[l.find("]") + 1:][:140]) for l in lines)
        bad = any(k in " ".join(lines) for k in ("guard", "exits", "failed"))
        out.append(f"<tr><td>{s}</td><td>{esc(job or 'idle')}</td><td class='{'bad' if (bad and not job) else ''} small'>{ev}</td></tr>")
    out.append("</table>")
    mem = 0
    for l in open("/proc/meminfo"):
        if l.startswith("MemAvailable"):
            mem = int(l.split()[1]) / 1048576
    return "\n".join(out), mem


def results_section(valid):
    rows = []
    for run in valid:
        m = run["m"][run["m"].t_s >= 20]
        rd = pd.concat([ready_series(m, r) for r in R], axis=1)
        rows.append(dict(cond=run["rid"].split("_")[1], policy=run["meta"]["policy"], seed=run["meta"]["seed"],
                         all4=100 * rd.all(axis=1).mean(), ge3=100 * (rd.sum(axis=1) >= 3).mean()))
    if not rows:
        return "<p>No finished valid runs yet.</p>", None
    df = pd.DataFrame(rows)
    pols = [p for p in ("hover", "centroid", "ai", "explore") if p in set(df.policy)]
    out = ["<table><tr><th>Condition</th>" + "".join(f"<th>{p}<br><span class=small>all-4 % (n)</span></th>" for p in pols)
           + "<th>centroid − hover<br><span class=small>paired seeds</span></th></tr>"]
    for c in [c for c in COND_ORDER if c in set(df.cond)]:
        sub = df[df.cond == c]
        tds = ""
        for p in pols:
            x = sub[sub.policy == p].all4
            tds += (f"<td>{x.mean():.1f} <span class=small>({len(x)})</span></td>" if len(x) else "<td class=na>–</td>")
        h = sub[sub.policy == "hover"].set_index("seed").all4
        ce = sub[sub.policy == "centroid"].set_index("seed").all4
        common = sorted(set(h.index) & set(ce.index))
        if common:
            dd = (ce[common] - h[common])
            diff = f"{dd.mean():+.1f} pp <span class=small>(n={len(common)}; " + ", ".join(f"{v:+.0f}" for v in dd) + ")</span>"
        else:
            diff = "–"
        tds += f"<td>{diff}</td>"
        out.append(f"<tr><td>{c}</td>{tds}</tr>")
    out.append("</table><p class=small>Means over finished, valid runs (excluded runs and short smoke runs left out). "
               "No verdicts here: the decision rule needs ≥3 paired seeds and a bootstrap CI (analyse.py).</p>")
    return "\n".join(out), df


def robots_section(valid, limit=30):
    out = ["<table><tr><th>Run</th><th>Robot</th><th>Ready %</th><th>C2 deliv %</th><th>C2 p95 ms</th>"
           "<th>AoI ms</th><th>LiDAR %</th><th>Thermal %</th><th>Video Mb/s</th><th>Frames %</th>"
           "<th>Video lat ms</th><th>In sync %</th><th>Longest outage s</th></tr>"]
    for run in sorted(valid, key=lambda r: -r["mtime"])[:limit]:
        m = run["m"][run["m"].t_s >= 20]
        name = run["rid"].replace("g3_", "").replace(f"_{VERSION}", "")
        for i, d in enumerate(per_robot(m)):
            out.append("<tr>" + (f"<td rowspan=4 class=small>{esc(name)}</td>" if i == 0 else "") +
                       f"<td>{d['robot']}</td>" + cell(d["ready"], good=90, bad=50) +
                       cell(d["c2_deliv"], "{:.2f}", good=99.9, bad=99) + cell(d["c2_p95"], "{:.0f}", good=50, bad=100, hib=False) +
                       cell(d["aoi"], "{:.0f}", good=1000, bad=2000, hib=False) + cell(d["lidar"], good=95, bad=90) +
                       cell(d["thermal"], good=95, bad=90) + cell(d["video"], "{:.2f}", good=0.48, bad=0.2) +
                       cell(d["frames"], good=95, bad=90) + cell(d["vlat"], "{:.0f}", good=1000, bad=5000, hib=False) +
                       cell(d["insync"], good=95, bad=80) + cell(d["outage"], "{:.0f}", good=60, bad=300, hib=False) + "</tr>")
    out.append("</table><p class=small>Medians over the run (after the 20 s warm-up); ready % and longest outage use the default duty-readiness thresholds.</p>")
    return "\n".join(out)


def validity_section(valid, limit=30):
    out = ["<table><tr><th>Run</th><th>Midhaul up %</th><th>UAV grounded %</th><th>C2 RTT ms</th>"
           "<th>Thermal &gt;100 % s</th><th>UL cap at floor %</th><th>Bridge crashes</th></tr>"]
    for run in sorted(valid, key=lambda r: -r["mtime"])[:limit]:
        v = validity(run)
        name = run["rid"].replace("g3_", "").replace(f"_{VERSION}", "")
        out.append(f"<tr><td class=small>{esc(name)}</td>" + cell(v["mh_up"], "{:.0f}", good=99, bad=90) +
                   cell(v["grounded"], "{:.0f}", good=0, bad=5, hib=False) + cell(v["c2rtt"], "{:.0f}", good=60, bad=150, hib=False) +
                   cell(v["th100"], "{:.0f}", good=0, bad=1, hib=False) + cell(v["capfloor"], "{:.1f}", good=5, bad=30, hib=False) +
                   cell(v["tracebacks"] if v["tracebacks"] is not None else float("nan"), "{:.0f}", good=0, bad=1, hib=False) + "</tr>")
    out.append("</table><p class=small>C2 RTT well above 1 ms proves traffic crossed the emulated 5G link (not loopback). "
               "UL cap at floor is expected while a robot is out of coverage.</p>")
    return "\n".join(out)


def live_section(runs):
    live = [r for r in runs if not r["done"] and time.time() - r["mtime"] < 120]
    if not live:
        return "<p>No run in flight.</p>"
    out = []
    for run in live:
        m = run["m"]
        t = m.t_s.max()
        w = m[m.t_s >= t - 60]
        out.append(f"<h3>{esc(run['stack'])}: {esc(run['rid'])} — t = {t:.0f} / {run['meta'].get('duration_s', MIN_DUR)} s, "
                   f"UAV {w.uav_agl.median():.0f} m AGL, midhaul {'up' if w.mh_up.iloc[-1] else 'DOWN'} ({w.mh_snr_db.iloc[-1]:.0f} dB)</h3>")
        out.append("<table><tr><th>Robot</th><th>Ready (last 60 s) %</th><th>C2 deliv %</th><th>C2 p95 ms</th><th>AoI ms</th>"
                   "<th>Video Mb/s</th><th>Video lat ms</th><th>In sync</th></tr>")
        for d in per_robot(w):
            out.append(f"<tr><td>{d['robot']}</td>" + cell(d["ready"], "{:.0f}", good=90, bad=50) +
                       cell(d["c2_deliv"], "{:.2f}", good=99.9, bad=99) + cell(d["c2_p95"], "{:.0f}", good=50, bad=100, hib=False) +
                       cell(d["aoi"], "{:.0f}", good=1000, bad=2000, hib=False) + cell(d["video"], "{:.2f}", good=0.48, bad=0.2) +
                       cell(d["vlat"], "{:.0f}", good=1000, bad=5000, hib=False) + cell(d["insync"], "{:.0f}", good=95, bad=80) + "</tr>")
        out.append("</table>")
    return "\n".join(out)


# ── UAV (drone) ────────────────────────────────────────────────────────────
def px4_log(run):
    p = REPO / "logs" / "stacks" / run["stack"] / f"px4_telemetry_{run['rid']}.csv"
    try:
        return pd.read_csv(p)
    except Exception:                                             # noqa: BLE001
        return None


def gs_xy(run):
    try:
        g = json.loads((REPO / "worlds/g3" / run["meta"]["world"][7:] / "world_meta.json").read_text())["ground_station"]
        return g["x"], g["y"]
    except Exception:                                             # noqa: BLE001
        return None


def uav_live(runs):
    live = [r for r in runs if not r["done"] and time.time() - r["mtime"] < 120]
    if not live:
        return "<p>No run in flight.</p>"
    out = ["<table><tr><th>Stack / run</th><th>Policy</th><th>Position x, y (m)</th><th>Height AGL (m)</th>"
           "<th>Speed (m/s)</th><th>Battery %</th><th>PX4 mode</th><th>Target x, y, z</th>"
           "<th>To ground station (m)</th><th>Midhaul SNR (dB)</th><th>MCS</th><th>Rate (Mb/s)</th><th>Midhaul</th></tr>"]
    for run in live:
        m = run["m"].iloc[-1]
        px = px4_log(run)
        p = px.iloc[-1] if px is not None and len(px) else None
        g = gs_xy(run)
        dgs = float(np.hypot(m.uav_x - g[0], m.uav_y - g[1])) if g else float("nan")
        out.append(f"<tr><td class=small>{esc(run['stack'])}: {esc(run['rid'].replace('g3_', ''))}</td>"
                   f"<td>{esc(run['meta']['policy'])}</td><td>{m.uav_x:.0f}, {m.uav_y:.0f}</td>"
                   + cell(m.uav_agl, "{:.0f}", good=10, bad=3)
                   + cell(p.speed_ms if p is not None else float("nan"), "{:.1f}")
                   + cell(p.battery_pct if p is not None else float("nan"), "{:.0f}", good=40, bad=25)
                   + f"<td class='{'' if p is not None and 'OFFBOARD' in str(p.flight_mode) else 'bad'}'>"
                     f"{esc(p.flight_mode if p is not None else '–')}</td>"
                   + f"<td>{m.tgt_x:.0f}, {m.tgt_y:.0f}, {m.tgt_z:.0f}</td>" + cell(dgs, "{:.0f}")
                   + cell(m.mh_snr_db, "{:.1f}", good=18, bad=8) + cell(m.mh_mcs, "{:.0f}")
                   + cell(m.mh_rate_mbit, "{:.0f}") + f"<td class='{'good' if m.mh_up else 'bad'}'>{'up' if m.mh_up else 'DOWN'}</td></tr>")
    out.append("</table>")
    return "\n".join(out)


def uav_section(valid, limit=30):
    out = ["<table><tr><th>Run</th><th>Policy</th><th>Flown (m)</th><th>Height AGL med / max (m)</th>"
           "<th>Max from home (m)</th><th>Battery used (pts)</th><th>Swaps</th><th>Failsafe (RTL) s</th>"
           "<th>Midhaul SNR min / med (dB)</th><th>Midhaul down %</th></tr>"]
    for run in sorted(valid, key=lambda r: -r["mtime"])[:limit]:
        m = run["m"][run["m"].t_s >= 20]
        px = px4_log(run)
        flown = float(np.hypot(np.diff(m.uav_x), np.diff(m.uav_y)).sum() + np.abs(np.diff(m.uav_z)).sum())
        far = float(np.hypot(m.uav_x, m.uav_y).max())
        if px is not None and len(px):
            b = px.battery_pct.dropna()
            used = float(b.iloc[0] - b.min()) if len(b) else float("nan")
            swaps = int(px.swaps.max())
            rtl = int((px.flight_mode.astype(str).str.contains("RETURN")).sum())
        else:
            used, swaps, rtl = float("nan"), 0, 0
        out.append(f"<tr><td class=small>{esc(run['rid'].replace('g3_', '').replace(f'_{VERSION}', ''))}</td>"
                   f"<td>{esc(run['meta']['policy'])}</td>" + cell(flown, "{:.0f}")
                   + f"<td>{m.uav_agl.median():.0f} / {m.uav_agl.max():.0f}</td>" + cell(far, "{:.0f}")
                   + cell(used, "{:.0f}") + f"<td>{swaps}</td>" + cell(rtl, "{:.0f}", good=0, bad=1, hib=False)
                   + f"<td>{m.mh_snr_db.min():.1f} / {m.mh_snr_db.median():.1f}</td>"
                   + cell(100 * (m.mh_up == 0).mean(), "{:.1f}", good=0, bad=1, hib=False) + "</tr>")
    out.append("</table><p class=small>Flown includes station-keeping in wind. Battery from PX4's simulated drain "
               "(SIM_BAT_DRAIN set for a ~2 h endurance); a swap is a return, landing, 180 s change and re-launch.</p>")
    return "\n".join(out)


CSS = """
:root{--bg:#fafaf8;--fg:#1d1d1b;--mut:#6b6b66;--line:#ddd;--good:#e5f4e4;--mid:#f9eeda;--bad:#fbebeb;--card:#fff}
@media (prefers-color-scheme: dark){:root{--bg:#161615;--fg:#ececea;--mut:#9a9a94;--line:#333;--good:#1f3b22;--mid:#3d3218;--bad:#4a1f1f;--card:#1e1e1d}}
body{background:var(--bg);color:var(--fg);font:14px/1.45 system-ui,sans-serif;margin:0;padding:16px;max-width:1300px}
h1{font-size:20px;margin:0 0 4px} h2{font-size:16px;margin:24px 0 8px} h3{font-size:14px;margin:12px 0 6px}
.small{font-size:12px;color:var(--mut)} table{border-collapse:collapse;background:var(--card);margin:4px 0;width:100%;overflow-x:auto;display:block}
th,td{border:1px solid var(--line);padding:4px 8px;text-align:left;white-space:nowrap} th{font-weight:600}
td.good{background:var(--good)} td.mid{background:var(--mid)} td.bad{background:var(--bad)} td.na{color:var(--mut)}
.kpis{display:flex;gap:12px;flex-wrap:wrap} .kpi{background:var(--card);border:1px solid var(--line);padding:8px 12px;border-radius:6px}
.kpi b{font-size:18px;display:block}
"""


def render():
    runs = load_runs()
    valid = [r for r in runs if r["done"] and not r["excluded"] and r["meta"].get("duration_s", 0) >= MIN_DUR]
    qhtml, running, n_left, eta, nfail = queue_section()
    shtml, mem = stacks_section(running)
    rhtml, _ = results_section(valid)
    page = f"""<!doctype html><html><head><meta charset=utf-8><meta name=viewport content="width=device-width,initial-scale=1">
<meta http-equiv=refresh content=60><title>SAR Campaign Dashboard</title><style>{CSS}</style></head><body>
<h1>SAR campaign dashboard ({esc(VERSION)})</h1>
<p class=small>Updated {datetime.now():%a %d %b %H:%M:%S} — refreshes every 60 s. Read-only view of ~/sar_queue and logs/stacks.</p>
<div class=kpis>
<div class=kpi><span class=small>Valid finished runs</span><b>{len(valid)}</b></div>
<div class=kpi><span class=small>Jobs left (incl. running)</span><b>{n_left}</b></div>
<div class=kpi><span class=small>Estimated queue end</span><b>{eta}</b></div>
<div class=kpi><span class=small>Failed jobs (incl. ones requeued)</span><b class="{'bad' if nfail else ''}">{nfail}</b></div>
<div class=kpi><span class=small>Memory available</span><b>{mem:.1f} GB</b></div>
</div>
<h2>Stacks</h2>{shtml}
<h2>Queue</h2>{qhtml}
<h2>Live: UAV (drone) now</h2>{uav_live(runs)}
<h2>Live: robots in flight runs (last 60 s)</h2>{live_section(runs)}
<h2>Results per condition and arm</h2>{rhtml}
<h2>Per-robot metrics per run (newest first)</h2>{robots_section(valid)}
<h2>UAV per run (newest first)</h2>{uav_section(valid)}
<h2>Validity checks (newest first)</h2>{validity_section(valid)}
</body></html>"""
    tmp = OUT.with_suffix(".tmp")
    tmp.write_text(page)
    os.replace(tmp, OUT)


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--loop", type=float, default=0)
    a = ap.parse_args()
    while True:
        try:
            render()
        except Exception as e:                                    # noqa: BLE001
            print(f"[dashboard] {datetime.now():%H:%M:%S} render failed: {e}", flush=True)
        if not a.loop:
            break
        time.sleep(a.loop)
