#!/usr/bin/env python3
"""sar_stream_sender.py — real application traffic from a SAR robot.

Runs INSIDE a robot's network namespace so the stream genuinely traverses
the 5G air interface (rfsim gNB -> UPF), not loopback:

    sudo ip netns exec robot_bravo python3 scripts/sar_stream_sender.py \
        --dst 10.0.0.201 --bind-dev oaitun_ue1p2 --robot-id BRAVO

It models a robot's uplink video + sensor feed: framed UDP packets (like an
RTP video flow) with a small JSON telemetry blob riding in the first packet
of every frame. Three sources:

  * CBR (default): every frame the same size, --bitrate-mbps / --fps.
  * --trace <name>.trace.csv: replays REAL encoded video frames made by
    scripts/video/encode_trace.py — their actual sizes, keyframe pattern
    and frame rate, and their actual bytes from <name>.h264 — looping, from
    --trace-offset so robots do not burst keyframes in step.
  * --ladder <name>.ladder.json: RATE-ADAPTIVE real video. The footage was
    encoded once per rate (a ladder, frame-aligned); a delay-based controller
    (scripts/video/rate_control.py) sets the encoder's target rate from the
    receiver's feedback (collector --feedback), and every frame is sent at the
    size the real encoder produced for it at the highest rung <= that target.
    Payload bytes are zeros: the network never looks inside them. Per-second
    rate decisions go to --rate-log.

Each packet is sequence- and timestamp-tagged so the collector (sar_stream_collector.py) can measure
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
FB = struct.Struct("!HIdI")             # feedback: magic, max_frame_id, owd_ms (<0: none), bytes
FB_MAGIC = 0x5AA6


def load_ladder(ladder_json):
    """(fps, rungs[(kbps, sizes[], keys[])]) — rungs sorted by rate."""
    import csv
    ladder_json = os.path.abspath(ladder_json)
    lad = json.load(open(ladder_json))
    d = os.path.dirname(ladder_json)
    rungs = []
    for e in lad["rungs"]:
        sizes, keys = [], []
        with open(os.path.join(d, e["trace"])) as f:
            for r in csv.DictReader(f):
                sizes.append(int(r["size_bytes"]))
                keys.append(r["is_key"] == "1")
        # Choose rungs by the rate the encoder ACHIEVED on this footage, not
        # the nominal target: at full resolution NVENC overshoots low targets
        # (MOBDrone 1920x1012: "0.25" came out at 0.48 Mb/s).
        rate_mbps = e.get("mean_mbps") or e["mbps"]
        rungs.append((float(rate_mbps) * 1000, sizes, keys))
    rungs.sort(key=lambda r: r[0])
    n = {len(r[1]) for r in rungs}
    if len(n) != 1:
        sys.exit(f"[sender] ladder rungs not frame-aligned: {n}")
    return float(lad["fps"]), rungs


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
                    help="start at this frame of the trace/ladder (loops)")
    ap.add_argument("--ladder", default=None,
                    help="rate-adaptive real video from <name>.ladder.json")
    ap.add_argument("--rate-log", default=None,
                    help="CSV of per-second rate decisions (ladder mode)")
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
    trace = ladder = ctl = rlog = None
    if args.ladder:
        sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "video"))
        from rate_control import DelayRateController
        fps, rungs = load_ladder(args.ladder)
        ladder = rungs
        frame_period = 1.0 / fps
        # Floor 50 kbit/s (the kernel cap's floor): below the lowest rung the
        # sender skips frames so its rate matches the target (frame credit).
        ctl = DelayRateController(50.0, rungs[-1][0], start_kbps=rungs[0][0],
                                  now=time.time())
        credit_bits = 0.0
        fps_sent = []                       # send times, for the rate log
        if args.rate_log:
            import csv
            rlog_f = open(args.rate_log, "w", newline="")
            rlog = csv.writer(rlog_f)
            rlog.writerow(["timestamp", "robot", "target_kbps", "rung_kbps",
                           "queue_delay_ms", "feedback_age_s", "action", "fps_sent"])
        print(f"[sender] {args.robot_id} -> {args.dst}:{args.port} LADDER "
              f"{os.path.basename(args.ladder)}: rungs {[r[0] / 1000 for r in rungs]} Mb/s, "
              f"{len(rungs[0][1])} frames @ {fps:g} fps, offset {args.trace_offset}"
              + (f" via {args.bind_dev}" if args.bind_dev else ""), flush=True)
    elif args.trace:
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
            if ladder:
                # Drain receiver feedback, then let the controller pick the rate.
                while True:
                    try:
                        # MSG_DONTWAIT: only the feedback read is non-blocking;
                        # sends stay blocking so a full buffer never drops video.
                        fb, _ = s.recvfrom(64, socket.MSG_DONTWAIT)
                    except OSError:          # BlockingIOError: nothing queued
                        break
                    if len(fb) >= FB.size:
                        mg, _, owd_ms, _ = FB.unpack_from(fb)
                        if mg == FB_MAGIC:
                            ctl.feedback(frame_start, owd_ms if owd_ms >= 0 else None)
                target = ctl.step(frame_start)
                rung = max((r for r in ladder if r[0] <= target), key=lambda r: r[0],
                           default=ladder[0])
                # Frame skipping below the lowest rung: earn target-rate credit
                # each frame period, send only when a whole frame is paid for.
                skip = False
                if target < ladder[0][0]:
                    i0 = (args.trace_offset + frame_id) % len(ladder[0][1])
                    credit_bits = min(credit_bits + target * 1000 * frame_period,
                                      2 * ladder[0][1][i0] * 8 + target * 1000)
                    skip = credit_bits < ladder[0][1][i0] * 8
                    if not skip:
                        credit_bits -= ladder[0][1][i0] * 8
                else:
                    credit_bits = 0.0
                fps_sent = [t for t in fps_sent if frame_start - t < 1.0]
                if rlog and int(frame_start) != int(frame_start - frame_period):
                    rlog.writerow([f"{frame_start:.3f}", args.robot_id, round(target),
                                   round(rung[0]),
                                   "" if ctl.qdelay is None else round(ctl.qdelay, 1),
                                   "" if ctl.t_fb is None else round(frame_start - ctl.t_fb, 2),
                                   ctl.action, len(fps_sent)])
                    rlog_f.flush()
                if skip:
                    # Not sent at all, so no frame_id is consumed: the
                    # collector's frame delivery stays a NETWORK metric; the
                    # lowered frame rate is in the rate log (fps_sent).
                    sleep = frame_period - (time.time() - frame_start)
                    if sleep > 0:
                        time.sleep(sleep)
                    continue
                fps_sent.append(frame_start)
            tele = _telemetry(args.robot_id, frame_id)
            if ladder:
                tele = tele[:-1] + (f',"rate_kbps":{round(target)},'
                                    f'"rung_kbps":{round(rung[0])}}}').encode()
            head = TELE_LEN.pack(len(tele)) + tele
            if ladder:
                i = (args.trace_offset + frame_id) % len(rung[1])
                size, is_key = rung[1][i], rung[2][i]
                stream_len = len(head) + size
                bodies = [head + b"\0" * (min(PKT_PAYLOAD, stream_len) - len(head))]
                left = stream_len - len(bodies[0])
                while left > 0:
                    bodies.append(b"\0" * min(PKT_PAYLOAD, left))
                    left -= PKT_PAYLOAD
                pif_field = len(bodies) | (KEY_FLAG if is_key else 0)
            elif trace:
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
