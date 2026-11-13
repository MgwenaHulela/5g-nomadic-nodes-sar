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
Both use low-latency settings a live robot camera would: no B-frames, VBR
around --mbps with a peak of 2x and a 1 s buffer. --keyframes picks how
pictures are refreshed:
  periodic       a keyframe every second (recording/broadcast style; big
                 bursts). nvenc and x264.
  start-only     one keyframe, then predicted frames only; a real low-latency
                 sender adds a keyframe only when the receiver asks. Smooth
                 traffic. nvenc and x264.
  intra-refresh  no keyframes after the first: every frame refreshes a band
                 of the picture, full refresh each second. x264 ONLY — ffmpeg
                 4.4's h264_nvenc has no intra-refresh option.

Bit-rate ladder (--ladder 0.5,1,2,3,4,6,8): encodes the same footage once per
rate and writes <out>_<rate>M.{h264,trace.csv,meta.json} plus <out>.ladder.json.
Frames are aligned across rungs (same sources, fps and frame count), so
sar_stream_sender.py --ladder can switch rung on any frame and send the size
the real encoder produced for that frame at the rate its controller chose.

"testsrc:<seconds>[:<pattern>]" generates a moving GStreamer test pattern. It exists to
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
        # testsrc:<seconds>[:<videotestsrc pattern>], default pinwheel. 'snow'
        # (random noise) cannot be compressed, so every ladder rung really hits
        # its rate: use it to test rate adaptation, never as "realistic" video.
        parts = src.split(":")
        n = int(float(parts[1]) * fps)
        pattern = parts[2] if len(parts) > 2 else "pinwheel"
        return (f"videotestsrc num-buffers={n} pattern={pattern} horizontal-speed=4 ! "
                f"video/x-raw,framerate={fps}/1 ! {raw}")
    return f'filesrc location="{src}" ! decodebin ! {raw}'


_RENDERED = {}


def render_testsrc(src, w, h, fps):
    """Render a test pattern once (near-lossless) so ffmpeg can read it."""
    key = (src, w, h, fps)
    if key not in _RENDERED:
        tmp = os.path.join(tempfile.gettempdir(),
                           f"encode_trace_{os.getpid()}_{w}x{h}_{src.replace(':', '_')}.mkv")
        run_pipeline(f"{source_desc(src, w, h, fps)} ! x264enc qp-max=1 speed-preset=ultrafast "
                     f'! matroskamux ! filesink location="{tmp}"')
        _RENDERED[key] = tmp
    return _RENDERED[key]


def encode_x264(src, w, h, fps, kbps, out_h264, keyframes="periodic"):
    kf = {"periodic": f"key-int-max={fps}",
          "start-only": "key-int-max=0",      # 0 = no periodic keyframes
          "intra-refresh": f"key-int-max={fps} intra-refresh=true"}[keyframes]
    enc = (f"x264enc tune=zerolatency speed-preset=veryfast bitrate={kbps} "
           f"vbv-buf-capacity=1000 {kf} bframes=0 ! "
           f"video/x-h264,profile=high ! h264parse ! "
           f"video/x-h264,stream-format=byte-stream,alignment=au")
    run_pipeline(f'{source_desc(src, w, h, fps)} ! {enc} ! '
                 f'filesink location="{out_h264}"')


def encode_nvenc(src, w, h, fps, kbps, out_h264, keyframes="periodic"):
    if keyframes == "intra-refresh":
        sys.exit("FATAL: ffmpeg 4.4 h264_nvenc has no intra-refresh; use "
                 "--keyframes start-only, or --encoder x264")
    if src.startswith("testsrc:"):
        src = render_testsrc(src, w, h, fps)
    cmd = ["ffmpeg", "-hide_banner", "-loglevel", "error", "-y", "-i", src,
           "-vf", f"scale={w}:{h},fps={fps}", "-an",
           "-c:v", "h264_nvenc", "-preset", "p4", "-tune", "ll",
           "-rc", "vbr", "-b:v", f"{kbps}k", "-maxrate", f"{2 * kbps}k",
           "-bufsize", f"{kbps}k", "-bf", "0",
           "-g", str(fps) if keyframes == "periodic" else "1000000000",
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
    ap.add_argument("--mbps", type=float, default=None,
                    help="target mean bit rate (required without --ladder)")
    ap.add_argument("--size", default="1280x720", help="WxH, e.g. 1920x1080")
    ap.add_argument("--fps", type=int, default=25)
    ap.add_argument("--encoder", choices=["auto", "nvenc", "x264"], default="auto")
    ap.add_argument("--license-note", default="",
                    help="dataset, licence and citation of the footage")
    ap.add_argument("--keyframes", choices=["periodic", "start-only", "intra-refresh"],
                    default="periodic", help="picture refresh scheme (see above)")
    ap.add_argument("--resume", action="store_true",
                    help="ladder: skip rungs already finished (their .meta.json, "
                         "written last, exists); unfinished rungs are redone")
    ap.add_argument("--ladder", default=None,
                    help="comma-separated Mb/s rungs, e.g. 0.5,1,2,3,4,6,8 "
                         "(--mbps is then ignored)")
    args = ap.parse_args()
    if not args.ladder and args.mbps is None:
        ap.error("--mbps is required unless --ladder is given")
    if args.ladder:
        rungs = sorted(float(v) for v in args.ladder.split(","))
        entries = []
        for r in rungs:
            sub = argparse.Namespace(**vars(args))
            sub.mbps, sub.ladder = r, None
            sub.out = f"{args.out}_{r:g}M"
            done = Path(sub.out + ".meta.json")
            if args.resume and done.exists():
                meta = json.loads(done.read_text())
                print(f"[encode] resume: {r:g} Mb/s already done "
                      f"({meta['frames']} frames, mean {meta['mean_mbps']} Mb/s)", flush=True)
            else:
                meta = encode_one(sub)
            entries.append({"mbps": r, "trace": os.path.basename(sub.out) + ".trace.csv",
                            "frames": meta["frames"], "mean_mbps": meta["mean_mbps"],
                            "peak_1s_mbps": meta["peak_1s_mbps"]})
        n = {e["frames"] for e in entries}
        if len(n) != 1:
            sys.exit(f"FATAL: rungs have different frame counts {n} — not frame-aligned")
        lad = {"created_utc": datetime.now(timezone.utc).isoformat(),
               "fps": args.fps, "frames": n.pop(), "keyframes": args.keyframes,
               "size": args.size, "sources": args.sources,
               "TEST_PATTERN_ONLY_NOT_FOR_RESULTS": any(s.startswith("testsrc:") for s in args.sources),
               "license_note": args.license_note, "rungs": entries}
        Path(f"{args.out}.ladder.json").write_text(json.dumps(lad, indent=2) + "\n")
        print(f"[encode] ladder {[e['mbps'] for e in entries]} Mb/s "
              f"-> {args.out}.ladder.json", flush=True)
    else:
        encode_one(args)


def encode_one(args):
    """Encode args.sources at args.mbps into args.out.*; return the meta dict."""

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
            (encode_nvenc if enc == "nvenc" else encode_x264)(src, w, h, args.fps, kbps, tmp,
                                                              args.keyframes)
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
                     "gop_frames": args.fps, "bframes": 0, "rate_control": "VBR",
                     "keyframes": args.keyframes},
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
    return meta


if __name__ == "__main__":
    main()
