#!/usr/bin/env python3
"""Analyse a capacity_test.py run, receiver-side.

The iperf3 clients' own summaries are unreliable here: under load the end-of-
test exchange often misses the client's timeout ("client has terminated"),
and the client's per-second figures count bytes handed to the sender's
kernel, not bytes delivered. So each flow is scored from its SERVER log
(server/iperfsrv_<ip>_5201.log, copied from /tmp after the test), matched to
the client JSON by the data socket's port. Steady state = receiver intervals
starting at >= STEADY_FROM s (TCP takes about 10 s to ramp over this link).

    python3 scripts/capacity_analyse.py logs/capacity_<ts>
writes <dir>/flows.csv, <dir>/summary.csv and prints the tables.
"""
import glob
import json
import re
import sys
from pathlib import Path

import pandas as pd

STEADY_FROM = 12.0
D = Path(sys.argv[1])
IP = {"alpha": "10.0.0.200", "bravo": "10.0.0.201", "charlie": "10.0.0.202", "delta": "10.0.0.203"}
UNIT = {"bits/sec": 1e-6, "Kbits/sec": 1e-3, "Mbits/sec": 1.0, "Gbits/sec": 1e3}


def server_flows(path):
    """port -> list of (start_s, end_s, mbps) receiver intervals."""
    flows, cur = {}, None
    for line in open(path, errors="replace"):
        m = re.search(r"connected to [\d.]+ port (\d+)", line)
        if m:
            cur = int(m.group(1)); flows[cur] = []; continue
        m = re.match(r"\[\s*\d+\]\s+([\d.]+)-([\d.]+)\s+sec\s+[\d.]+ \w+\s+([\d.]+) (\S+)\s*$", line)
        if m and cur is not None:
            flows[cur].append((float(m.group(1)), float(m.group(2)),
                               float(m.group(3)) * UNIT[m.group(4)]))
    return flows


srv = {r: server_flows(D / "server" / f"iperfsrv_{ip}_5201.log") for r, ip in IP.items()
       if (D / "server" / f"iperfsrv_{ip}_5201.log").exists()}
rows = []
for f in sorted(glob.glob(str(D / "iperf" / "*.json"))):
    name = Path(f).stem; test, robot = name.rsplit("_", 1)
    try:
        port = json.load(open(f))["start"]["connected"][0]["local_port"]
    except Exception:  # noqa: BLE001 -- client never connected
        rows.append(dict(test=test, robot=robot, status="no connection")); continue
    iv = srv.get(robot, {}).get(port)
    if not iv:
        rows.append(dict(test=test, robot=robot, port=port, status="not in server log")); continue
    dur = sum(e - s for s, e, _ in iv)
    st = [(s, e, m) for s, e, m in iv if s >= STEADY_FROM]
    stdur = sum(e - s for s, e, _ in st)
    rows.append(dict(test=test, robot=robot, port=port, status="ok",
                     recv_s=round(dur, 1),
                     mean_mbps=round(sum((e - s) * m for s, e, m in iv) / dur, 2) if dur else None,
                     steady_mbps=round(sum((e - s) * m for s, e, m in st) / stdur, 2) if stdur else None,
                     steady_s=round(stdur, 1)))
fl = pd.DataFrame(rows)
sat = pd.read_csv(D / "saturation.csv")[["test", "robot", "ploss_db"]]
fl = fl.merge(sat, on=["test", "robot"], how="left")
if (D / "sweep.csv").exists():
    sw = pd.read_csv(D / "sweep.csv")[["test", "ploss_db", "bridge_d_horiz_m"]].assign(robot="alpha")
    fl = fl.merge(sw, on=["test", "robot"], how="left", suffixes=("", "_sw"))
    fl["ploss_db"] = fl.ploss_db.fillna(fl.pop("ploss_db_sw"))
fl.to_csv(D / "flows.csv", index=False)
print(fl.to_string(index=False))

s = fl[fl.test.str.startswith("sat_")].copy()
s["n"] = s.test.str.extract(r"n(\d)").astype(int); s["rep"] = s.test.str.extract(r"r(\d)").astype(int)
tot = s.groupby(["n", "rep"]).agg(flows_ok=("status", lambda x: (x == "ok").sum()),
                                  total_steady=("steady_mbps", "sum"),
                                  per_robot_min=("steady_mbps", "min"),
                                  per_robot_max=("steady_mbps", "max")).reset_index()
print("\n== saturation, receiver-side steady state (Mb/s) ==\n", tot.to_string(index=False))
summ = tot.groupby("n").agg(reps=("rep", "size"), total_mean=("total_steady", "mean"),
                            total_min=("total_steady", "min"), total_max=("total_steady", "max"),
                            per_robot_mean=("per_robot_min", "mean")).round(2)
summ["per_robot_mean"] = (summ.total_mean / summ.index).round(2)
summ.to_csv(D / "summary.csv"); print("\n", summ.to_string())

c = pd.read_csv(D / "cpu_threads.csv"); c.cpu_pct = pd.to_numeric(c.cpu_pct, errors="coerce")
c["n"] = c.test.str.extract(r"n(\d)").astype(float)
print("\n== nr-softmodem threads, mean CPU % during saturation ==")
print(c.groupby(["n", "thread"]).cpu_pct.mean().round(1).sort_values(ascending=False)
      .groupby(level=0).head(3).to_string())
g = pd.read_csv(D / "gnb_stats.csv")
g = g[g.goodput_mbps > 0]
print("\n== gNB UL MAC stats for transmitting UEs (median per test) ==")
print(g.groupby("test")[["mcs", "qm", "nprb", "snr_db", "bler"]].median().to_string())
