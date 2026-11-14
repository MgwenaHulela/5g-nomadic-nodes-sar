#!/usr/bin/env python3
"""Apply the midhaul radio (scripts/midhaul.py) to F1 + MAVLink. Runs as root.

The channel bridge computes the UAV-to-ground link every tick and writes
/tmp/sar_midhaul.json; this loop turns it into the netem band that
scripts/f1_delay.sh installs on lo for CU<->DU and MAVLink traffic only:

  tc qdisc change dev lo parent 1:4 handle 40: netem delay D rate R loss L limit N

    sudo python3 scripts/midhaul_shaper.py      # started by start_full_stack.sh

If the bridge stops updating (file older than STALE_S), the last link is
kept and a warning printed once; the run's setup checks catch a dead bridge.
"""
import json
import os
import subprocess
import sys
import time

STATE = "/tmp/sar_midhaul.json"
INTERVAL_S = 0.25
STALE_S = 5.0
# Queue on the radio, in packets. A real drone data link buffers a few
# hundred frames; netem's 10000 default would hide congestion as minutes of
# delay (the forest UE-queue lesson).
LIMIT = int(os.environ.get("SAR_MH_QUEUE_PKTS", "500"))
HERE = os.path.dirname(os.path.abspath(__file__))


def tc(*args):
    return subprocess.run(["tc", *args], capture_output=True, text=True)


def main():
    base = os.environ.get("SAR_MH_LATENCY_MS", "2.0")
    # Install the prio/netem/filter structure (same filters as fixed F1 delay).
    r = subprocess.run(["bash", os.path.join(HERE, "f1_delay.sh"), "set", base],
                       capture_output=True, text=True)
    print(r.stdout.strip(), r.stderr.strip(), flush=True)
    if r.returncode != 0:
        sys.exit("FATAL: could not install the F1 netem band")
    with open("/tmp/sar_f1_delay", "w") as f:       # run labelling: radio, not a fixed delay
        f.write("radio 0\n")
    last, warned, n = None, False, 0
    while True:
        time.sleep(INTERVAL_S)
        try:
            age = time.time() - os.path.getmtime(STATE)
            s = json.load(open(STATE))
        except (OSError, ValueError):
            continue
        if age > STALE_S:
            if not warned:
                print(f"[midhaul] WARNING: link state {age:.0f} s old (bridge stopped?) — holding last", flush=True)
                warned = True
            continue
        warned = False
        cur = (round(s["delay_ms"], 2), round(s["rate_mbit"], 1), round(s["loss_pct"], 1))
        if cur == last:
            continue
        cmd = ["qdisc", "change", "dev", "lo", "parent", "1:4", "handle", "40:", "netem",
               "delay", f"{cur[0]}ms", "rate", f"{cur[1]}mbit", "limit", str(LIMIT)]
        if cur[2] > 0:
            cmd += ["loss", "random", f"{cur[2]}%"]
        r = tc(*cmd)
        if r.returncode != 0:
            print(f"[midhaul] tc failed: {r.stderr.strip()}", flush=True)
            continue
        n += 1
        if last is None or (cur[2] >= 100) != (last[2] >= 100) or n % 200 == 0:
            print(f"[midhaul] {s.get('t', '')} d={s['d3d_m']} m snr={s['snr_db']} dB mcs={s['mcs']} "
                  f"rate={cur[1]} Mb/s delay={cur[0]} ms loss={cur[2]} % "
                  f"{'LINK DOWN' if cur[2] >= 100 else ''} ({n} updates)", flush=True)
        last = cur


if __name__ == "__main__":
    main()
