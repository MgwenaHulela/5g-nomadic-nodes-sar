#!/usr/bin/env python3
"""Ground side of the robot sensor streams: reassembles messages and logs,
per stream and per second, what an operator would see:

  sent        messages the robot sent in the window (from msg_id gaps)
  delivered   messages with ALL fragments received
  delivery_pct, goodput_kbps, latency_ms (mean), latency_p95_ms, aoi_ms
  (age of the newest delivered message; a row every second, outages included)

    python3 sensor_collector.py --bind 10.0.0.200 --port 5501 --robot alpha --csv out.csv
"""
import argparse
import csv
import os
import socket
import sys
import time
from datetime import datetime, timezone

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from sensor_wire import HDR, MAGIC, STREAMS  # noqa: E402


LOST_S = float(os.environ.get("SAR_SENSOR_LOST_S", "5.0"))   # same 5 s horizon as before


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--bind", required=True)
    ap.add_argument("--port", type=int, required=True)
    ap.add_argument("--robot", required=True)
    ap.add_argument("--csv", required=True)
    a = ap.parse_args()
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 8 << 20)
    s.bind((a.bind, a.port))
    s.settimeout(0.2)
    new = not os.path.exists(a.csv)
    f = open(a.csv, "a", newline="")
    w = csv.writer(f)
    if new:
        w.writerow(["timestamp", "robot", "stream", "sent", "delivered", "delivery_pct",
                    "goodput_kbps", "latency_ms", "latency_p95_ms", "aoi_ms"])
    # per stream: msg_id -> [frags_got, frag_count, first_send_ts, bytes, last_arrival]
    pend = {k: {} for k in STREAMS}
    last_id = {k: 0 for k in STREAMS}
    win = {k: {"sent": 0, "deliv": 0, "bytes": 0, "lat": []} for k in STREAMS}
    t_win = time.time()
    # Age of information: send time of the NEWEST complete message delivered.
    # A row is written every second for every stream seen so far, even when
    # nothing arrived: an outage must show as missing data (AoI growing),
    # not as missing rows (the old behaviour skipped empty seconds).
    newest = {k: None for k in STREAMS}
    while True:
        try:
            data = s.recv(2048)
        except socket.timeout:
            data = None
        now = time.time()
        if data and len(data) >= HDR.size:
            magic, st, mid, idx, cnt, ts, plen = HDR.unpack_from(data)
            if magic == MAGIC and st in pend:
                # A message counts as SENT in the window where it is resolved:
                # delivered (last fragment in) or lost (LOST_S after it was first
                # expected). Counting it at its first fragment and delivering it at
                # its last split multi-fragment thermal frames across a second
                # boundary: 8/9 then 9/8, a false <95 % second (fixed 15 Nov).
                if mid > last_id[st]:
                    if last_id[st]:                    # ids skipped entirely: expected, maybe lost
                        for j in range(max(last_id[st] + 1, mid - 100), mid):
                            pend[st].setdefault(j, [0, None, None, 0, now])
                    pend[st][mid] = [0, cnt, ts, 0, now]
                    last_id[st] = mid
                rec = pend[st].get(mid)                # None: already resolved (late duplicate)
                if rec is not None:
                    if rec[1] is None:
                        rec[1], rec[2] = cnt, ts
                    rec[0] += 1
                    rec[3] += len(data)
                    if rec[0] >= rec[1]:
                        newest[st] = rec[2] if newest[st] is None else max(newest[st], rec[2])
                        win[st]["sent"] += 1
                        win[st]["deliv"] += 1
                        win[st]["bytes"] += rec[3]
                        win[st]["lat"].append((now - rec[2]) * 1000)
                        del pend[st][mid]
        if now - t_win >= 1.0:
            span = now - t_win
            ts_iso = datetime.now(timezone.utc).isoformat()
            for st, name in STREAMS.items():
                v = win[st]
                for mid in [m for m, r in pend[st].items() if now - r[4] > LOST_S]:
                    v["sent"] += 1                             # lost for good
                    del pend[st][mid]
                if newest[st] is None and v["sent"] == 0 and not pend[st]:
                    continue                                   # stream not started yet
                lat = sorted(v["lat"])
                w.writerow([ts_iso, a.robot, name, v["sent"], v["deliv"],
                            f"{100.0 * v['deliv'] / v['sent']:.1f}" if v["sent"] else "",
                            f"{v['bytes'] * 8 / 1000 / span:.1f}",
                            f"{sum(lat) / len(lat):.1f}" if lat else "",
                            f"{lat[int(0.95 * (len(lat) - 1))]:.1f}" if lat else "",
                            f"{(now - newest[st]) * 1000:.0f}" if newest[st] is not None else ""])
                win[st] = {"sent": 0, "deliv": 0, "bytes": 0, "lat": []}
            f.flush()
            t_win = now


if __name__ == "__main__":
    main()
