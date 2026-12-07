#!/usr/bin/env python3
"""Cell capacity test for the NOMS paper (results.tex capacity TODO).

Run on a stack brought up by start_full_stack.sh (open field, all four robots)
with NO auto_patrol, NO uplink cap and NO video, so iperf3 is the only load.

Part A: saturation. The UAV hovers at (0, 0, 40 m). For n = 1, 2, 4 robots,
  each of the first n robots sends a TCP iperf3 uplink flow from its own
  network namespace at the same time (DUR s, first 2 s excluded). REPS
  repeats per n. During each test it logs:
  - per-thread CPU of nr-softmodem (top -H, 1 s);
  - the gNB's per-UE MAC statistics lines (UL MCS, Qm, NPRB, SNR, BLER,
    goodput) appended to /tmp/gnb.log during the test.
Part B: signal-quality sweep, alpha only. The UAV is moved horizontally away
  from alpha at 40 m, so channel_bridge.py raises alpha's uplink path loss
  the same way a mission does. At each step: settle, read the ploss the bridge
  last sent for gnb_ue0_alpha_ul (from /tmp/ch_bridge.log), one iperf3 test,
  and the gNB statistics. It stops before the radio-link-failure cliff
  (ploss >= PLOSS_STOP), because a real RLF kills the UE process.

Writes logs/capacity_<ts>/: saturation.csv, sweep.csv, cpu_threads.csv,
gnb_stats.csv, raw iperf3 JSON per test, and run.log. Nothing else on the
stack is changed: no config file is edited; the UAV pose is set via gz, as
the bridge's own validation sweep does.

    python3 -u scripts/capacity_test.py [--reps 3] [--dur 30]
"""
from __future__ import annotations

import argparse
import csv
import json
import os
import re
import subprocess
import sys
import threading
import time
from datetime import datetime
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
WORLD = "sar_open_field"
SUDO = os.environ.get("SAR_SUDO_PASS", "")
ROBOTS = [  # name, netns, iperf3 server (root ns), bridge UL model name
    ("alpha", "robot_alpha", "10.0.0.200", "gnb_ue0_alpha_ul"),
    ("bravo", "robot_bravo", "10.0.0.201", "gnb_ue1_bravo_ul"),
    ("charlie", "robot_charlie", "10.0.0.202", "gnb_ue2_charlie_ul"),
    ("delta", "robot_delta", "10.0.0.203", "gnb_ue3_delta_ul"),
]
UAV_ALT = 40.0
SWEEP_OFFSETS = [0, 40, 80, 120, 160, 200, 250, 300, 350]
PLOSS_STOP = 38.0          # dB; the RLF cliff is near 45 dB (memory: 45dB RLF cliff)
GNB_LOG = Path("/tmp/gnb.log")
BRIDGE_LOG = Path("/tmp/ch_bridge.log")

UL_RE = re.compile(r"UE (\w+): ulsch_rounds (\S+), ulsch_errors (\d+), ulsch_DTX (\d+), "
                   r"BLER ([\d.]+) MCS \((\d+)\) (\d+) \(Qm (\d+).*?NPRB (\d+)\s+SNR ([-\d.]+).*?"
                   r"goodput ([\d.]+) Mbps")


def log(msg, fh):
    line = f"[{datetime.now():%H:%M:%S}] {msg}"
    print(line, flush=True)
    fh.write(line + "\n"); fh.flush()


def sudo(cmd, timeout):
    return subprocess.run(["sudo", "-S", "-p", ""] + cmd, input=SUDO + "\n",
                          capture_output=True, text=True, timeout=timeout)


def gz_set_pose(model, x, y, z):
    req = f'name: "{model}" position: {{x: {x}, y: {y}, z: {z}}}'
    subprocess.run(["gz", "service", "-s", f"/world/{WORLD}/set_pose", "--reqtype",
                    "gz.msgs.Pose", "--reptype", "gz.msgs.Boolean", "--timeout", "2000",
                    "--req", req], capture_output=True, text=True, check=True, timeout=10)


def gz_get_xy(model):
    out = subprocess.run(["gz", "topic", "-e", "-t", f"/model/{model}/pose", "-n", "1"],
                         capture_output=True, text=True, timeout=8).stdout
    i = out.rfind(f'name: "{model}"\n')
    if i < 0:
        raise RuntimeError(f"no world pose for {model}")
    c = out[i:]
    gx = re.search(r"x:\s*([-\d.eE+]+)", c); gy = re.search(r"y:\s*([-\d.eE+]+)", c)
    return (float(gx.group(1)) if gx else 0.0, float(gy.group(1)) if gy else 0.0)


def last_ploss(model):
    """Last ploss channel_bridge.py sent for this model, from its stdout log."""
    with open(BRIDGE_LOG, "rb") as f:
        f.seek(max(0, BRIDGE_LOG.stat().st_size - 200_000))
        tail = f.read().decode(errors="replace")
    m = re.findall(rf"{model} \(:\d+:\d+\) -> ploss ([\d.]+)dB \(d=([\d.]+)m", tail)
    return (float(m[-1][0]), float(m[-1][1])) if m else (float("nan"), float("nan"))


def iperf(ns, ip, dur, out_json):
    p = subprocess.run(["sudo", "-S", "-p", "", "ip", "netns", "exec", ns, "timeout", "-k", "2",
                        str(dur + 15), "iperf3", "-c", ip, "-p", "5201", "-t", str(dur),
                        "-O", "2", "-J"], input=SUDO + "\n", capture_output=True, text=True,
                       timeout=dur + 20)
    out_json.write_text(p.stdout or p.stderr)
    try:
        d = json.loads(p.stdout)
        return (d["end"]["sum_received"]["bits_per_second"] / 1e6,
                d["end"]["sum_sent"].get("retransmits", 0), d.get("error", ""))
    except Exception as e:  # noqa: BLE001
        return float("nan"), None, f"parse: {e}"


def softmodem_pid():
    p = subprocess.run(["pgrep", "-x", "nr-softmodem"], capture_output=True, text=True)
    pids = p.stdout.split()
    return pids[0] if pids else None


def cpu_sampler(pid, secs, test_id, rows):
    """top -H for nr-softmodem threads, one sample a second (needs root to see them all)."""
    p = sudo(["top", "-H", "-b", "-d", "1", "-n", str(secs), "-p", pid], timeout=secs + 15)
    t = 0
    for line in p.stdout.splitlines():
        if line.startswith("top -"):
            t += 1; continue
        f = line.split()
        if len(f) >= 12 and f[0].isdigit():
            rows.append(dict(test=test_id, sample=t, tid=f[0], cpu_pct=f[8], thread=" ".join(f[11:])))


def gnb_offset():
    return GNB_LOG.stat().st_size


def gnb_stats(since, test_id, rows):
    with open(GNB_LOG, "rb") as f:
        f.seek(since); txt = f.read().decode(errors="replace")
    for m in UL_RE.finditer(txt):
        rows.append(dict(test=test_id, rnti=m.group(1), ul_errors=m.group(3), bler=m.group(5),
                         mcs_table=m.group(6), mcs=m.group(7), qm=m.group(8), nprb=m.group(9),
                         snr_db=m.group(10), goodput_mbps=m.group(11)))


def write(path, rows):
    if not rows:
        return
    keys = list(dict.fromkeys(k for r in rows for k in r))
    with open(path, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=keys); w.writeheader(); w.writerows(rows)


def preflight(fh):
    ok = True
    if not SUDO:
        log("FATAL: SAR_SUDO_PASS not set", fh); return False
    if subprocess.run(["pgrep", "-f", "auto_patrol[.]py"], capture_output=True).returncode == 0:
        log("FATAL: auto_patrol is running; this test needs an idle stack", fh); ok = False
    if not softmodem_pid():
        log("FATAL: nr-softmodem not running", fh); ok = False
    ns = sudo(["ip", "netns", "list"], timeout=10).stdout
    for name, n, *_ in ROBOTS:
        if n not in ns:
            log(f"FATAL: netns {n} missing", fh); ok = False
    for name, n, ip, model in ROBOTS:
        pl, _ = last_ploss(model)
        if pl != pl or pl == 0.0:
            log(f"FATAL: no live ploss for {model} (bridge not driving the channel)", fh); ok = False
    return ok


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--reps", type=int, default=3)
    ap.add_argument("--dur", type=int, default=30)
    ap.add_argument("--sweep-dur", type=int, default=15)
    ap.add_argument("--skip-sweep", action="store_true")
    a = ap.parse_args()

    out = REPO / f"logs/capacity_{datetime.now():%Y%m%d_%H%M%S}"
    (out / "iperf").mkdir(parents=True)
    fh = open(out / "run.log", "w")
    log(f"capacity test -> {out}  reps={a.reps} dur={a.dur}s", fh)
    if not preflight(fh):
        sys.exit(1)
    pid = softmodem_pid()
    sat, cpu, gnb, sweep = [], [], [], []

    gz_set_pose("sar_uav", 0.0, 0.0, UAV_ALT); time.sleep(8)
    log("UAV at (0, 0, 40 m); robot ploss: " + ", ".join(
        f"{r[0]} {last_ploss(r[3])[0]:.1f} dB" for r in ROBOTS), fh)

    # Part A: saturation, interleaved so n is not confounded with time
    for rep in range(1, a.reps + 1):
        for n in (1, 2, 4):
            tid = f"sat_n{n}_r{rep}"
            act = ROBOTS[:n]
            pl = {r[0]: last_ploss(r[3])[0] for r in act}
            off = gnb_offset()
            res = {}
            th = [threading.Thread(target=lambda r=r: res.__setitem__(
                r[0], iperf(r[1], r[2], a.dur, out / "iperf" / f"{tid}_{r[0]}.json"))) for r in act]
            cth = threading.Thread(target=cpu_sampler, args=(pid, a.dur + 2, tid, cpu))
            cth.start(); [t.start() for t in th]; [t.join() for t in th]; cth.join()
            gnb_stats(off, tid, gnb)
            for r in act:
                mbps, rtx, err = res[r[0]]
                sat.append(dict(test=tid, n_robots=n, rep=rep, robot=r[0], mbps=round(mbps, 3),
                                retransmits=rtx, ploss_db=pl[r[0]], error=err))
            log(f"{tid}: " + ", ".join(f"{k} {v[0]:.2f}" for k, v in res.items())
                + f"  total {sum(v[0] for v in res.values() if v[0] == v[0]):.2f} Mb/s", fh)
            write(out / "saturation.csv", sat); write(out / "cpu_threads.csv", cpu)
            write(out / "gnb_stats.csv", gnb)
            time.sleep(5)

    # Part B: signal-quality sweep, alpha only
    if not a.skip_sweep:
        ax, ay = gz_get_xy("sar_ground_alpha")
        log(f"sweep: alpha at ({ax:.1f}, {ay:.1f})", fh)
        try:
            for d in SWEEP_OFFSETS:
                gz_set_pose("sar_uav", ax + d, ay, UAV_ALT); time.sleep(8)
                pl, dh = last_ploss("gnb_ue0_alpha_ul")
                if pl != pl or pl >= PLOSS_STOP:
                    log(f"sweep stop at offset {d} m: ploss {pl:.1f} dB >= {PLOSS_STOP}", fh); break
                tid = f"sweep_{d}m"; off = gnb_offset()
                mbps, rtx, err = iperf("robot_alpha", "10.0.0.200", a.sweep_dur,
                                       out / "iperf" / f"{tid}_alpha.json")
                gnb_stats(off, tid, gnb)
                sweep.append(dict(test=tid, offset_m=d, bridge_d_horiz_m=dh, ploss_db=pl,
                                  mbps=round(mbps, 3), retransmits=rtx, error=err))
                log(f"{tid}: ploss {pl:.1f} dB d={dh:.0f} m -> {mbps:.2f} Mb/s", fh)
                write(out / "sweep.csv", sweep); write(out / "gnb_stats.csv", gnb)
        finally:
            gz_set_pose("sar_uav", 0.0, 0.0, UAV_ALT)
    log("done", fh)


if __name__ == "__main__":
    main()
