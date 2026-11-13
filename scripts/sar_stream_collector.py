#!/usr/bin/env python3
"""sar_stream_collector.py — receives a SAR robot's 5G video+telemetry
stream and reports REAL application-level QoS.

Runs on the host (default namespace), bound to the data-network IP the
robot streams to (the same IPs iperf uses: 10.0.0.200 alpha / 10.0.0.201
bravo):

    python3 scripts/sar_stream_collector.py --bind 10.0.0.201 --robot-id BRAVO

Because sender and collector share this host's wall clock, one-way latency
is measured directly from the packet's send timestamp. Every second it
prints — and optionally logs to CSV — the metrics that tell the streaming
story as the robot moves through the urban world:

    goodput (Mbps)        bytes actually delivered
    frame delivery (%)    frames with ALL packets received / frames sent
    packet loss (%)       from per-frame sequence gaps
    latency / jitter (ms) send->recv delay and its variation

At LoS these sit near 100% / full bitrate / low latency; behind buildings
(NLoS) frame delivery and goodput fall and latency/jitter climb — the same
degradation the channel model injects into the RAN.
"""
import argparse
import csv
import socket
import statistics
import struct
import time
from datetime import datetime, timezone

MAGIC = 0x5AA5
HDR = struct.Struct("!HIHHdH")          # magic frame_id pkt_idx pkts_in_frame send_ts payload_len
KEY_FLAG = 0x8000                        # pkts_in_frame bit 15: keyframe (trace mode)
FB = struct.Struct("!HIdI")             # feedback: magic, max_frame_id, owd_ms (<0: none), bytes
FB_MAGIC = 0x5AA6
FB_EVERY_S = 0.2
TELE_LEN = struct.Struct("!H")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--bind", default="0.0.0.0", help="host data-net IP to listen on")
    ap.add_argument("--port", type=int, default=5600)
    ap.add_argument("--robot-id", default="ROBOT")
    ap.add_argument("--csv", default=None, help="path to append per-second metrics")
    ap.add_argument("--duration", type=float, default=0.0, help="0 = run until Ctrl-C")
    ap.add_argument("--feedback", action="store_true",
                    help="every 0.2 s report the median one-way delay of the video "
                         "packets back to the sender (over the 5G downlink), like "
                         "RTCP; drives sar_stream_sender.py --ladder")
    args = ap.parse_args()

    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    s.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 4 << 20)
    s.bind((args.bind, args.port))
    s.settimeout(0.05 if args.feedback else 0.5)
    print(f"[collector] {args.robot_id} listening on {args.bind}:{args.port}",
          flush=True)

    writer = None
    if args.csv:
        new = not __import__("os").path.exists(args.csv)
        cf = open(args.csv, "a", newline="")
        writer = csv.writer(cf)
        if new:
            # New columns go at the END: video_streams.py reads by name.
            writer.writerow(["timestamp", "robot", "goodput_mbps",
                             "frame_delivery_pct", "pkt_loss_pct",
                             "latency_ms", "jitter_ms",
                             "frames_sent", "frames_delivered", "last_telemetry",
                             "key_frames_seen", "key_frames_delivered"])

    # per-window accumulators
    frames = {}            # frame_id -> [received_pkts, pkts_in_frame, is_key]
    win_bytes = 0
    lat_samples = []
    last_tele = ""
    win_start = time.time()
    t_end = time.time() + args.duration if args.duration > 0 else None
    fb_addr, fb_owd, fb_bytes, fb_maxfid, fb_t = None, [], 0, 0, time.time()

    def flush_window():
        nonlocal win_bytes, lat_samples
        now = time.time()
        span = now - win_start
        goodput = win_bytes * 8 / 1e6 / span if span > 0 else 0.0
        lat = statistics.mean(lat_samples) * 1000 if lat_samples else float("nan")
        jit = statistics.pstdev(lat_samples) * 1000 if len(lat_samples) > 1 else 0.0
        # Only evaluate frames the sender has moved past (settled); keep the
        # newest, still-arriving frame for the next window so a frame that
        # straddles the 1 s boundary isn't miscounted as partially lost.
        if frames:
            max_fid = max(frames)
            settled = sorted(fid for fid in frames if fid < max_fid)
        else:
            settled = []
        if settled:
            frames_sent = settled[-1] - settled[0] + 1     # includes lost frame_ids
            delivered = sum(1 for fid in settled
                            if frames[fid][0] >= frames[fid][1])
            # Every packet carries its frame's packet count, so frames with at
            # least one packet are exact. A frame lost COMPLETELY left no
            # count: estimate it at the mean size of the frames seen (exact
            # for CBR, an estimate for real VBR video).
            seen_pif = [frames[fid][1] for fid in settled]
            missing = frames_sent - len(settled)
            exp = sum(seen_pif) + missing * (sum(seen_pif) / len(seen_pif))
            got = sum(min(frames[fid][0], frames[fid][1]) for fid in settled)
            loss = 100.0 * (1 - got / exp) if exp else 0.0
            delivery = 100.0 * delivered / frames_sent if frames_sent else 0.0
            # Keyframes: only frames with >=1 packet reveal their type, so
            # these count keyframes SEEN, not keyframes sent.
            key_seen = sum(1 for fid in settled if frames[fid][2])
            key_deliv = sum(1 for fid in settled
                            if frames[fid][2] and frames[fid][0] >= frames[fid][1])
            for fid in settled:
                del frames[fid]
        else:
            frames_sent = delivered = key_seen = key_deliv = 0
            loss = delivery = 0.0
        ts = datetime.now(timezone.utc).isoformat()
        print(f"[{args.robot_id}] goodput={goodput:5.2f}Mbps  "
              f"frames={delivered}/{frames_sent} ({delivery:5.1f}%)  "
              f"pktloss={loss:5.1f}%  lat={lat:6.1f}ms  jit={jit:5.1f}ms",
              flush=True)
        if writer:
            writer.writerow([ts, args.robot_id, f"{goodput:.3f}",
                             f"{delivery:.1f}", f"{loss:.1f}",
                             f"{lat:.1f}" if lat == lat else "",
                             f"{jit:.1f}", frames_sent, delivered, last_tele,
                             key_seen, key_deliv])
            cf.flush()
        win_bytes = 0
        lat_samples = []

    try:
        while t_end is None or time.time() < t_end:
            try:
                data, addr = s.recvfrom(2048)
            except socket.timeout:
                data = None
            if data and len(data) >= HDR.size:
                magic, fid, pidx, pif, send_ts, plen = HDR.unpack_from(data)
                if magic == MAGIC:
                    rec = frames.setdefault(fid, [0, pif & ~KEY_FLAG, bool(pif & KEY_FLAG)])
                    rec[0] += 1
                    win_bytes += len(data)
                    owd = max(0.0, time.time() - send_ts)
                    lat_samples.append(owd)
                    if args.feedback:
                        fb_addr = addr
                        fb_owd.append(owd)
                        fb_bytes += len(data)
                        fb_maxfid = max(fb_maxfid, fid)
                    if pidx == 0:
                        body = data[HDR.size:]
                        if len(body) >= TELE_LEN.size:
                            (tl,) = TELE_LEN.unpack_from(body)
                            if 0 < tl <= len(body) - TELE_LEN.size:
                                last_tele = body[TELE_LEN.size:TELE_LEN.size + tl].decode("utf-8", "replace")
            if args.feedback and fb_addr and time.time() - fb_t >= FB_EVERY_S:
                med = sorted(fb_owd)[len(fb_owd) // 2] * 1000 if fb_owd else -1.0
                try:
                    s.sendto(FB.pack(FB_MAGIC, fb_maxfid, med, fb_bytes), fb_addr)
                except OSError:
                    pass
                fb_owd, fb_bytes, fb_t = [], 0, time.time()
            if time.time() - win_start >= 1.0:
                flush_window()
                win_start = time.time()
    except KeyboardInterrupt:
        pass
    print(f"[collector] {args.robot_id} stopped", flush=True)


if __name__ == "__main__":
    main()
