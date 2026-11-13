#!/usr/bin/env python3
"""Encode real footage into a replayable video trace for the robot streams.

    python3 scripts/video/encode_trace.py --out traces/mob_4M \\
        --mbps 4 --size 1280x720 clip1.mp4 clip2.mp4 ...
    python3 scripts/video/encode_trace.py --out traces/testpattern_4M \\
        --mbps 4 --size 1280x720 testsrc:120          # pipeline test ONLY

Writes three files next to --out:
  <out>.h264        the encoded H.264 byte stream (Annex B, one access unit
                    per frame, concatenated)
  <out>.trace.csv   frame, pts_s, offset, size_bytes, is_key — one row per
                    frame; offset/size index into <out>.h264
  <out>.meta.json   sources (with sha256), encoder and settings, achieved
                    mean/peak bit rate, keyframe stats, licence note

sar_stream_sender.py --trace <out>.trace.csv replays the frames over the 5G
uplink at their real sizes and timing, so every run carries IDENTICAL,
realistic variable-bit-rate traffic (keyframe bursts included).

Encoders (--encoder):
  nvenc  ffmpeg h264_nvenc on the GPU (needs ffmpeg). Ubuntu 22.04's
         GStreamer 1.20 nvh264enc cannot be used: driver 595 rejects all of
         its legacy presets ("Selected preset not supported").
  x264   GStreamer x264enc on the CPU (always available).
  auto   nvenc if ffmpeg is installed, else x264 (default).
Both use low-latency settings a live robot camera would: no B-frames, one
keyframe per second, VBR around --mbps with a peak of 2x and a 1 s buffer.

"testsrc:<seconds>" generates a moving GStreamer test pattern. It exists to
test the pipeline and is marked as such in the meta file: never use a
test-pattern trace for results.
"""
import argparse
import csv
import hashlib
import json
import os
import shutil
import subprocess
import sys
import tempfile
from datetime import datetime, timezone
from pathlib import Path

import gi
gi.require_version("Gst", "1.0")
from gi.repository import Gst  # noqa: E402


def sha256(path):
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def run_pipeline(desc, on_sample=None):
    """Run a gst-launch style pipeline to EOS; feed appsink 'sink' buffers to on_sample."""
    pipe = Gst.parse_launch(desc)
    if on_sample:
        sink = pipe.get_by_name("sink")
        sink.set_property("emit-signals", True)
        sink.set_property("sync", False)
        sink.connect("new-sample", lambda s: (on_sample(s.emit("pull-sample")),
                                              Gst.FlowReturn.OK)[1])
    pipe.set_state(Gst.State.PLAYING)
    bus = pipe.get_bus()
    msg = bus.timed_pop_filtered(Gst.CLOCK_TIME_NONE,
                                 Gst.MessageType.EOS | Gst.MessageType.ERROR)
    pipe.set_state(Gst.State.NULL)
    if msg.type == Gst.MessageType.ERROR:
        err, dbg = msg.parse_error()
        sys.exit(f"FATAL: GStreamer: {err.message}\n{dbg}")


def source_desc(src, w, h, fps):
    """GStreamer source producing raw video at w x h, fps."""
    raw = (f"videoconvert ! videoscale ! videorate ! "
           f"video/x-raw,format=I420,width={w},height={h},framerate={fps}/1")
    if src.startswith("testsrc:"):
        n = int(float(src.split(":", 1)[1]) * fps)
        # 'ball' over a moving 'snow'-free background compresses unrealistically
        # well; 'pinwheel' + horizontal motion gives continuous change.
        return (f"videotestsrc num-buffers={n} pattern=pinwheel horizontal-speed=4 ! "
                f"video/x-raw,framerate={fps}/1 ! {raw}")
    return f'filesrc location="{src}" ! decodebin ! {raw}'


def encode_x264(src, w, h, fps, kbps, out_h264):
    enc = (f"x264enc tune=zerolatency speed-preset=veryfast bitrate={kbps} "
           f"vbv-buf-capacity=1000 key-int-max={fps} bframes=0 ! "
           f"video/x-h264,profile=high ! h264parse ! "
           f"video/x-h264,stream-format=byte-stream,alignment=au")
    run_pipeline(f'{source_desc(src, w, h, fps)} ! {enc} ! '
                 f'filesink location="{out_h264}"')


def encode_nvenc(src, w, h, fps, kbps, out_h264):
    if src.startswith("testsrc:"):
        # Render the test pattern to a lossless-ish intermediate first.
        tmp = out_h264 + ".src.mkv"
        run_pipeline(f"{source_desc(src, w, h, fps)} ! x264enc qp-max=1 speed-preset=ultrafast "
                     f'! matroskamux ! filesink location="{tmp}"')
        src = tmp
    cmd = ["ffmpeg", "-hide_banner", "-loglevel", "error", "-y", "-i", src,
           "-vf", f"scale={w}:{h},fps={fps}", "-an",
           "-c:v", "h264_nvenc", "-preset", "p4", "-tune", "ll",
           "-rc", "vbr", "-b:v", f"{kbps}k", "-maxrate", f"{2 * kbps}k",
           "-bufsize", f"{kbps}k", "-g", str(fps), "-bf", "0",
           "-f", "h264", out_h264]
    r = subprocess.run(cmd, capture_output=True, text=True)
    if r.returncode:
        sys.exit(f"FATAL: ffmpeg h264_nvenc failed:\n{r.stderr}")


def split_access_units(in_h264, out_h264, writer, frame0, t0, fps):
    """Re-parse to one buffer per access unit; append to out_h264 + trace rows."""
    state = {"frame": frame0, "fh": open(out_h264, "ab")}

    def on_sample(sample):
        buf = sample.get_buffer()
        ok, info = buf.map(Gst.MapFlags.READ)
        if not ok:
            return
        data = bytes(info.data)
        buf.unmap(info)
        is_key = not buf.has_flags(Gst.BufferFlags.DELTA_UNIT)
        off = state["fh"].tell()
        state["fh"].write(data)
        i = state["frame"]
        writer.writerow([i, f"{t0 + (i - frame0) / fps:.4f}", off, len(data), int(is_key)])
        state["frame"] += 1

    run_pipeline(f'filesrc location="{in_h264}" ! h264parse ! '
                 f'video/x-h264,stream-format=byte-stream,alignment=au ! '
                 f'appsink name=sink', on_sample)
    state["fh"].close()
    return state["frame"]


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("sources", nargs="+", help="video files, or testsrc:<seconds>")
    ap.add_argument("--out", required=True, help="output prefix, e.g. traces/mob_4M")
    ap.add_argument("--mbps", type=float, required=True, help="target mean bit rate")
    ap.add_argument("--size", default="1280x720", help="WxH, e.g. 1920x1080")
    ap.add_argument("--fps", type=int, default=25)
    ap.add_argument("--encoder", choices=["auto", "nvenc", "x264"], default="auto")
    ap.add_argument("--license-note", default="",
                    help="dataset, licence and citation of the footage")
    args = ap.parse_args()

    Gst.init(None)
    enc = args.encoder
    if enc == "auto":
        enc = "nvenc" if shutil.which("ffmpeg") else "x264"
    if enc == "nvenc" and not shutil.which("ffmpeg"):
        sys.exit("FATAL: --encoder nvenc needs ffmpeg (not installed)")
    w, h = (int(v) for v in args.size.lower().split("x"))
    kbps = int(args.mbps * 1000)
    test_only = any(s.startswith("testsrc:") for s in args.sources)

    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    out_h264, out_csv, out_meta = (str(out) + ".h264", str(out) + ".trace.csv",
                                   str(out) + ".meta.json")
    for f in (out_h264, out_csv):
        if os.path.exists(f):
            os.remove(f)

    srcs_meta = []
    frame = 0
    with open(out_csv, "w", newline="") as cf, tempfile.TemporaryDirectory() as td:
        wr = csv.writer(cf)
        wr.writerow(["frame", "pts_s", "offset", "size_bytes", "is_key"])
        for k, src in enumerate(args.sources):
            if not src.startswith("testsrc:") and not os.path.isfile(src):
                sys.exit(f"FATAL: no such file: {src}")
            tmp = os.path.join(td, f"enc{k}.h264")
            print(f"[encode] {k + 1}/{len(args.sources)} {src} -> {enc} {w}x{h}@{args.fps} "
                  f"{args.mbps:g} Mb/s", flush=True)
            (encode_nvenc if enc == "nvenc" else encode_x264)(src, w, h, args.fps, kbps, tmp)
            f0 = frame
            frame = split_access_units(tmp, out_h264, wr, frame, frame / args.fps, args.fps)
            srcs_meta.append({"source": src, "frames": frame - f0,
                              "sha256": None if src.startswith("testsrc:") else sha256(src)})

    sizes, keys = [], []
    with open(out_csv) as f:
        for r in csv.DictReader(f):
            sizes.append(int(r["size_bytes"]))
            keys.append(r["is_key"] == "1")
    if not sizes:
        sys.exit("FATAL: no frames encoded")
    dur = len(sizes) / args.fps
    per_s = [sum(sizes[i:i + args.fps]) * 8 / 1e6 for i in range(0, len(sizes), args.fps)]
    key_sz = [s for s, k in zip(sizes, keys) if k]
    oth_sz = [s for s, k in zip(sizes, keys) if not k]
    meta = {
        "created_utc": datetime.now(timezone.utc).isoformat(),
        "TEST_PATTERN_ONLY_NOT_FOR_RESULTS": test_only,
        "encoder": "ffmpeg h264_nvenc (GPU)" if enc == "nvenc" else "GStreamer x264enc (CPU)",
        "settings": {"target_mbps": args.mbps, "peak_mbps": 2 * args.mbps,
                     "buffer_s": 1.0, "width": w, "height": h, "fps": args.fps,
                     "gop_frames": args.fps, "bframes": 0, "rate_control": "VBR"},
        "fps": args.fps,
        "frames": len(sizes), "duration_s": round(dur, 2),
        "mean_mbps": round(sum(sizes) * 8 / 1e6 / dur, 3),
        "peak_1s_mbps": round(max(per_s), 3), "min_1s_mbps": round(min(per_s), 3),
        "keyframes": len(key_sz),
        "mean_keyframe_bytes": round(sum(key_sz) / len(key_sz)) if key_sz else None,
        "mean_other_frame_bytes": round(sum(oth_sz) / len(oth_sz)) if oth_sz else None,
        "h264_sha256": sha256(out_h264),
        "sources": srcs_meta,
        "license_note": args.license_note,
    }
    Path(out_meta).write_text(json.dumps(meta, indent=2) + "\n")
    print(f"[encode] {len(sizes)} frames, {dur:.0f} s, mean {meta['mean_mbps']} Mb/s, "
          f"1-s peak {meta['peak_1s_mbps']} Mb/s, keyframe ~{meta['mean_keyframe_bytes']} B "
          f"vs other ~{meta['mean_other_frame_bytes']} B -> {out_csv}", flush=True)
    if test_only:
        print("[encode] TEST PATTERN: pipeline test only — never use for results", flush=True)


if __name__ == "__main__":
    main()
