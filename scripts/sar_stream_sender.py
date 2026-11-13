#!/usr/bin/env python3
"""sar_stream_sender.py — real application traffic from a SAR robot.

Runs INSIDE a robot's network namespace so the stream genuinely traverses
the 5G air interface (rfsim gNB -> UPF), not loopback:

    sudo ip netns exec robot_bravo python3 scripts/sar_stream_sender.py \
        --dst 10.0.0.201 --bind-dev oaitun_ue1p2 --robot-id BRAVO

It models a robot's uplink video + sensor feed: framed UDP packets (like an
RTP video flow) with a small JSON telemetry blob riding in the first packet
of every frame. Two sources:

  * CBR (default): every frame the same size, --bitrate-mbps / --fps.
  * --trace <name>.trace.csv: replays REAL encoded video frames made by
    scripts/video/encode_trace.py — their actual sizes, keyframe pattern
    and frame rate, and their actual bytes from <name>.h264 — looping, from
    --trace-offset so robots do not burst keyframes in step. Each packet is sequence-
and timestamp-tagged so the collector (sar_stream_collector.py) can measure
real application-level goodput, frame-delivery ratio, packet loss, one-way
latency and jitter — all of which degrade as the robot goes NLoS behind a
building, because the same channel model shaping iperf shapes this too.

Wire format per packet (network byte order):
    magic(H)=0x5AA5  frame_id(I)  pkt_idx(H)  pkts_in_frame(H)
    send_ts(d)  payload_len(H)  then payload_len bytes.
pkts_in_frame bit 15 (KEY_FLAG) marks a keyframe; CBR never sets it, so the
CBR wire format is unchanged. Packet 0 of each frame carries tele_len(H) +
telemetry JSON, then (CBR) padding or (trace) the frame's first video bytes.
"""
import argparse
import json
import math
import os
import random
import socket
import struct
import sys
import time

MAGIC = 0x5AA5
HDR = struct.Struct("!HIHHdH")          # 20 bytes
PKT_PAYLOAD = 1200                       # keeps total under a ~1400 MTU
TELE_LEN = struct.Struct("!H")
KEY_FLAG = 0x8000                        # in pkts_in_frame: frame is a keyframe


def load_trace(trace_csv):
    """(fps, frames[(offset, size, is_key)], h264 bytes) from encode_trace.py."""
    import csv
    trace_csv = os.path.abspath(trace_csv)
    meta = json.load(open(trace_csv.replace(".trace.csv", ".meta.json")))
    data = open(trace_csv.replace(".trace.csv", ".h264"), "rb").read()
    frames = []
    with open(trace_csv) as f:
        for r in csv.DictReader(f):
            frames.append((int(r["offset"]), int(r["size_bytes"]), r["is_key"] == "1"))
    if not frames:
        sys.exit(f"[sender] empty trace {trace_csv}")
    return float(meta["fps"]), frames, data


def _telemetry(robot_id, frame_id):
    """A small synthetic sensor blob — the 'data' the robot is streaming."""
    return json.dumps({
        "robot": robot_id,
        "frame": frame_id,
        "batt_pct": round(max(0.0, 100.0 - frame_id * 0.001), 2),
        "temp_c": round(22.0 + 3.0 * math.sin(frame_id / 90.0), 2),
        "co_ppm": round(5.0 + max(0.0, random.gauss(0, 2)), 1),
        "gps_fix": True,
    }, separators=(",", ":")).encode()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--dst", required=True, help="collector IP (host data-net IP)")
    ap.add_argument("--port", type=int, default=5600)
    ap.add_argument("--bind-dev", default=None, help="egress tun, e.g. oaitun_ue1p2")
    ap.add_argument("--src-ip", default=None, help="bind source to the UE IP")
    ap.add_argument("--robot-id", default="ROBOT")
    ap.add_argument("--bitrate-mbps", type=float, default=3.0)
    ap.add_argument("--fps", type=int, default=15)
    ap.add_argument("--duration", type=float, default=0.0, help="0 = run forever")
    ap.add_argument("--trace", default=None,
                    help="replay real encoded frames from <name>.trace.csv")
    ap.add_argument("--trace-offset", type=int, default=0,
                    help="start at this frame of the trace (loops)")
    args = ap.parse_args()

    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    if args.bind_dev:
        try:
            s.setsockopt(socket.SOL_SOCKET, socket.SO_BINDTODEVICE,
                         (args.bind_dev + "\0").encode())
        except (PermissionError, OSError) as e:
            print(f"[sender] SO_BINDTODEVICE({args.bind_dev}) skipped: {e}",
                  file=sys.stderr)
    if args.src_ip:
        try:
            s.bind((args.src_ip, 0))
        except OSError as e:
            print(f"[sender] bind src {args.src_ip} skipped: {e}", file=sys.stderr)

    dst = (args.dst, args.port)
    trace = None
    if args.trace:
        fps, tframes, tdata = load_trace(args.trace)
        trace = (tframes, tdata)
        frame_period = 1.0 / fps
        mean_mbps = sum(f[1] for f in tframes) * 8 / 1e6 / (len(tframes) / fps)
        print(f"[sender] {args.robot_id} -> {args.dst}:{args.port} TRACE "
              f"{os.path.basename(args.trace)}: {len(tframes)} frames @ {fps:g} fps, "
              f"mean {mean_mbps:.2f} Mbps, offset {args.trace_offset}"
              + (f" via {args.bind_dev}" if args.bind_dev else ""), flush=True)
    else:
        bytes_per_frame = int(args.bitrate_mbps * 1e6 / 8 / args.fps)
        pkts_per_frame = max(1, math.ceil(bytes_per_frame / PKT_PAYLOAD))
        frame_period = 1.0 / args.fps
        print(f"[sender] {args.robot_id} -> {args.dst}:{args.port} "
              f"{args.bitrate_mbps} Mbps @ {args.fps} fps "
              f"({pkts_per_frame} pkts/frame, {PKT_PAYLOAD}B each)"
              + (f" via {args.bind_dev}" if args.bind_dev else ""), flush=True)

    frame_id = 0
    t_end = time.time() + args.duration if args.duration > 0 else None
    sent_pkts = 0
    t0 = time.time()
    try:
        while t_end is None or time.time() < t_end:
            frame_start = time.time()
            tele = _telemetry(args.robot_id, frame_id)
            head = TELE_LEN.pack(len(tele)) + tele
            if trace:
                tframes, tdata = trace
                off, size, is_key = tframes[(args.trace_offset + frame_id) % len(tframes)]
                stream = head + tdata[off:off + size]
                bodies = [stream[i:i + PKT_PAYLOAD]
                          for i in range(0, len(stream), PKT_PAYLOAD)]
                pif_field = len(bodies) | (KEY_FLAG if is_key else 0)
            else:
                bodies = [head + b"\0" * max(0, PKT_PAYLOAD - len(head))]
                bodies += [b"\0" * PKT_PAYLOAD] * (pkts_per_frame - 1)
                pif_field = pkts_per_frame
            for pkt_idx, body in enumerate(bodies):
                hdr = HDR.pack(MAGIC, frame_id, pkt_idx, pif_field,
                               time.time(), len(body))
                try:
                    s.sendto(hdr + body, dst)
                    sent_pkts += 1
                except OSError:
                    pass
            frame_id += 1
            # pace to the frame rate
            sleep = frame_period - (time.time() - frame_start)
            if sleep > 0:
                time.sleep(sleep)
    except KeyboardInterrupt:
        pass
    dur = time.time() - t0
    print(f"[sender] done: {frame_id} frames, {sent_pkts} pkts in {dur:.1f}s "
          f"(~{sent_pkts*(HDR.size+PKT_PAYLOAD)*8/1e6/max(dur,1e-3):.2f} Mbps offered)",
          flush=True)


if __name__ == "__main__":
    main()
