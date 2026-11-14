#!/usr/bin/env python3
"""Describe the testbed setup a run is made on, so runs from different setups
are never pooled by accident.

    python3 scripts/run_setup.py --tag      # e.g. icgpc1-cudu-f1d10
    python3 scripts/run_setup.py            # full description as JSON

auto_patrol.py writes this description to logs/setup_<run_id>.json at the
start of every research run, and run_research_campaign.sh prefixes its run
IDs with the tag.

Tag = <host>-<layout>[-f1d<ms>[j<jitter>]]
  host    SAR_HOST_TAG if set, else the hostname. The 17 lab-PC runs predate
          this file and carry no tag: anything tagged is a newer setup.
  layout  mono (single gNB) or cudu (CU/DU over F1): SAR_SPLIT if set (what
          restart_ran.sh starts; a campaign names its run before the stack
          is up), else what is running. The JSON flags a SAR_SPLIT that
          disagrees with what is running.
  f1d     F1 one-way delay from scripts/f1_delay.sh (/tmp/sar_f1_delay).
  tdl<ns> fading channel on (SAR_CHANNEL=tdl, delay spread in ns).
  px4     UAV flown by PX4 SITL (SAR_UAV=px4), not teleported.
  nopin   radio-core pinning switched off (SAR_RADIO_CPU=none).
  par<N>s<K> stack K of N parallel namespaced stacks (scripts/stack_ns/).
"""
import json
import os
import platform
import socket
import subprocess
import sys
from datetime import datetime, timezone
from pathlib import Path

REPO = Path(__file__).resolve().parent.parent
F1_STATE = Path("/tmp/sar_f1_delay")
GNB_CONFS = {"mono": "gnb.sa.band78.rfsim.conf",
             "cu": "gnb-cu.f1.conf",
             "du": "gnb-du.f1.rfsim.conf"}


def _run(cmd, cwd=None):
    try:
        return subprocess.run(cmd, capture_output=True, text=True, cwd=cwd,
                              timeout=10).stdout.strip()
    except (OSError, subprocess.SubprocessError):
        return ""


def _num(s):
    f = float(s)
    return int(f) if f.is_integer() else f


def f1_delay():
    """(one-way ms, jitter ms) as last set by f1_delay.sh; (0, 0) if none."""
    try:
        ms, jit = F1_STATE.read_text().split()[:2]
        return _num(ms), _num(jit)
    except (OSError, ValueError):
        return 0, 0


def _gnb_pids(conf):
    out = _run(["pgrep", "-f", f"nr-softmodem.*{conf}"])
    return [int(p) for p in out.split()]


def _affinity(pid, tid=None):
    path = f"/proc/{pid}/task/{tid}/status" if tid else f"/proc/{pid}/status"
    try:
        for line in Path(path).read_text().splitlines():
            if line.startswith("Cpus_allowed_list:"):
                return line.split(":", 1)[1].strip()
    except OSError:
        pass
    return None


def _thread_tid(pid, name):
    """TID of the first thread of `pid` whose comm is `name`."""
    try:
        for t in Path(f"/proc/{pid}/task").iterdir():
            if (t / "comm").read_text().strip() == name:
                return int(t.name)
    except OSError:
        pass
    return None


def running_layout():
    """What is actually running: mono, cudu, cudu-partial or none."""
    if _gnb_pids(GNB_CONFS["mono"]):
        return "mono"
    cu, du = _gnb_pids(GNB_CONFS["cu"]), _gnb_pids(GNB_CONFS["du"])
    if cu and du:
        return "cudu"
    return "cudu-partial" if (cu or du) else "none"


def _uav():
    """UAV flight setup (SAR_UAV): static teleport, or PX4 with wind/battery."""
    mode = os.environ.get("SAR_UAV", "static")
    d = {"mode": mode}
    if mode == "px4":
        px4 = Path(os.environ.get("PX4_DIR", Path.home() / "PX4-Autopilot"))
        d.update({
            "px4_version": _run(["git", "-C", str(px4), "describe", "--tags", "--always"]),
            "wind_ms": float(os.environ.get("SAR_WIND_MS", "5.0")),
            "wind_from_deg": float(os.environ.get("SAR_WIND_FROM_DEG", "270")),
            "wind_gust_frac": float(os.environ.get("SAR_WIND_GUST", "0.3")),
            "endurance_min": float(os.environ.get("SAR_PX4_ENDURANCE_MIN", "120")),
            "endurance_note": "assumption (user, 14 Nov): ~2 h, i.e. a hybrid/large SAR drone, not a stock x500 battery",
            "swap_at_pct": float(os.environ.get("SAR_PX4_SWAP_PCT", "25")),
            "swap_s": float(os.environ.get("SAR_PX4_SWAP_S", "180")),
            "takeoff_alt_m": float(os.environ.get("SAR_PX4_ALT", "40")),
            "mavlink": "PX4 udp 14600 -> ground 127.0.0.30:14601 (delayed with F1)",
            "telemetry_log": "logs/px4_telemetry_<run_id>.csv",
        })
    return d


def _channel(oai_dir):
    """Small-scale fading setup (SAR_CHANNEL) and whether the rfsim library
    carries the fading-redraw patch (oai_patches/rfsim_fading_regen.patch)."""
    mode = os.environ.get("SAR_CHANNEL", "awgn")
    lib = Path(oai_dir) / "cmake_targets/ran_build/build/librfsimulator.so"
    try:
        patched = b"SAR_RFSIM_REGEN_US" in lib.read_bytes()
    except OSError:
        patched = None
    d = {"mode": mode, "rfsim_regen_patch_in_lib": patched}
    if mode != "awgn":
        d.update({"model": ("TDL-A (LoS via runtime Rician factor)" if mode == "tdl"
                            else "flat 1-tap Rayleigh/Rician (LoS via runtime Rician factor)"),
                  "delay_spread_ns": (float(os.environ.get("SAR_TDL_DS_NS", "100"))
                                      if mode == "tdl" else 0.0),
                  "regen_us": float(os.environ.get("SAR_RFSIM_REGEN_US", "1000")),
                  "fading_log": "logs/channel_fading_log.csv"})
    return d


def _video():
    """Video source (SAR_VIDEO) and, for a trace, its identity and stats."""
    src = os.environ.get("SAR_VIDEO", "cbr")
    d = {"source": src}
    if src == "cbr":
        d["cbr_mbps"] = float(os.environ.get("SAR_VIDEO_MBPS", "1.5"))
        return d
    p = Path(src.split(":", 1)[1]).expanduser()
    if not p.is_absolute():
        p = REPO / p
    if src.startswith("adaptive:"):
        try:
            lad = json.loads(p.read_text())
            d.update({k: lad.get(k) for k in ("fps", "frames", "keyframes", "size",
                                              "license_note",
                                              "TEST_PATTERN_ONLY_NOT_FOR_RESULTS")})
            d["rungs_mbps"] = [r["mbps"] for r in lad["rungs"]]
            d["rung_mean_mbps"] = [r["mean_mbps"] for r in lad["rungs"]]
            d["controller"] = "scripts/video/rate_control.py (delay-based AIMD)"
        except (OSError, ValueError, KeyError) as e:
            d["error"] = f"ladder unreadable: {e}"
        return d
    try:
        m = json.loads(Path(str(p).replace(".trace.csv", ".meta.json")).read_text())
        d.update({k: m.get(k) for k in ("encoder", "mean_mbps", "peak_1s_mbps",
                                        "frames", "h264_sha256", "license_note",
                                        "TEST_PATTERN_ONLY_NOT_FOR_RESULTS")})
        d["resolution"] = f'{m["settings"]["width"]}x{m["settings"]["height"]}'
    except (OSError, ValueError, KeyError) as e:
        d["error"] = f"trace meta unreadable: {e}"
    return d


def _midhaul():
    """F1 midhaul: fixed netem delay (f1_delay.sh) or the UAV-to-ground radio
    (SAR_MIDHAUL=radio, scripts/midhaul.py) with its assumed parameters."""
    if os.environ.get("SAR_MIDHAUL") != "radio":
        return {"mode": "fixed (scripts/f1_delay.sh)"}
    sys.path.insert(0, str(REPO / "scripts"))
    import midhaul
    gs = None
    try:
        sys.path.insert(0, str(REPO / "scripts"))
        from site_ground import Ground
        world = os.environ.get("SAR_WORLD", "sar_open_field")
        gs = midhaul.gs_position(world, Ground(world))
    except Exception as e:                       # noqa: BLE001 — record, never fail a run label
        gs = f"unavailable: {e}"
    return {"mode": "radio", "ground_station_antenna_xyz": gs, **midhaul.params(),
            "log": "logs/midhaul_log.csv"}


def setup_tag():
    host = os.environ.get("SAR_HOST_TAG") or socket.gethostname()
    # SAR_SPLIT, when set, is what the caller's restart_ran.sh starts — a
    # campaign names its run before bringing the stack up, while the PREVIOUS
    # layout may still be running. Otherwise describe what is running.
    running = running_layout()
    layout = os.environ.get("SAR_SPLIT") or (running if running in ("mono", "cudu") else "mono")
    tag = f"{host}-{layout}"
    ms, jit = f1_delay()
    if os.environ.get("SAR_MIDHAUL") == "radio":
        tag += "-mhradio"          # F1 over the geometry-driven UAV-ground radio
    elif layout == "cudu" and ms:
        tag += f"-f1d{ms}" + (f"j{jit}" if jit else "")
    ch = os.environ.get("SAR_CHANNEL", "awgn")
    if ch == "tdl":
        tag += f"-tdl{os.environ.get('SAR_TDL_DS_NS', '100')}"
    elif ch != "awgn":
        tag += f"-{ch}"
    if os.environ.get("SAR_UAV", "static") == "px4":
        tag += "-px4"
    if os.environ.get("SAR_RADIO_CPU") == "none":
        tag += "-nopin"
    # Upgrade 6: a stack in its own namespaces (scripts/stack_ns/). The number
    # of stacks running at once changes the CPU load, so it is in the tag:
    # par<N>s<K> = stack K of N. Never pool par<N> runs with N > 1 and
    # single-stack runs without checking they agree.
    if os.environ.get("SAR_STACK_ID"):
        tag += f"-par{os.environ.get('SAR_PARALLEL_STACKS', '1')}s{os.environ['SAR_STACK_ID']}"
    return tag


def describe():
    oai_dir = os.environ.get("OAI_DIR", str(Path.home() / "openairinterface5g"))
    radio_conf = GNB_CONFS["du"] if running_layout().startswith("cudu") else GNB_CONFS["mono"]
    radio_pids = _gnb_pids(radio_conf)
    ms, jit = f1_delay()
    gpu = _run(["nvidia-smi", "--query-gpu=name,driver_version",
                "--format=csv,noheader"])
    cpu = ""
    try:
        cpu = next(l.split(":", 1)[1].strip()
                   for l in Path("/proc/cpuinfo").read_text().splitlines()
                   if l.startswith("model name"))
    except (OSError, StopIteration):
        pass
    declared = os.environ.get("SAR_SPLIT")
    running = running_layout()
    return {
        "setup_tag": setup_tag(),
        "written_utc": datetime.now(timezone.utc).isoformat(),
        "host": socket.gethostname(),
        "gnb_layout_declared": declared,
        "gnb_layout_running": running,
        "layout_mismatch": declared is not None and running not in (declared, "none"),
        "f1_delay_ms_one_way": ms if running.startswith("cudu") else None,
        "f1_jitter_ms": jit if running.startswith("cudu") else None,
        "radio_cpu_requested": os.environ.get("SAR_RADIO_CPU", "2 (default)"),
        "radio_thread_cpu_affinity": next(
            (_affinity(p, t) for p in radio_pids
             if (t := _thread_tid(p, "ru_thread"))), None),
        "radio_process_cpu_affinity": _affinity(radio_pids[0]) if radio_pids else None,
        "midhaul": _midhaul(),
        "stack_id": os.environ.get("SAR_STACK_ID"),
        "parallel_stacks": int(os.environ.get("SAR_PARALLEL_STACKS", "1")),
        "reserved_radio_cpus": os.environ.get("SAR_RESERVED_CPUS"),
        "world": os.environ.get("SAR_WORLD", "sar_open_field"),
        "robots": os.environ.get("SAR_ROBOTS", "alpha,bravo,charlie,delta"),
        "uplink_cap": os.environ.get("SAR_UL_CAP", "unknown (not set by caller)"),
        "video": _video(),
        "channel": _channel(oai_dir),
        "uav": _uav(),
        "oai_dir": oai_dir,
        "oai_commit": _run(["git", "-C", oai_dir, "rev-parse", "--short", "HEAD"]),
        "sar_sim_commit": _run(["git", "rev-parse", "--short", "HEAD"], cwd=REPO),
        "sar_sim_dirty": bool(_run(["git", "status", "--porcelain", "--untracked-files=no"], cwd=REPO)),
        "open5gs": _run(["dpkg-query", "-W", "-f=${Version}", "open5gs"]),
        "cpu": cpu,
        "gpu": gpu,
        "kernel": platform.release(),
        "os": _run(["lsb_release", "-ds"]),
    }


def write(path, run_id, **extra):
    d = describe()
    d["run_id"] = run_id
    d.update(extra)
    Path(path).write_text(json.dumps(d, indent=2) + "\n")
    return d


if __name__ == "__main__":
    if "--tag" in sys.argv[1:]:
        print(setup_tag())
    else:
        print(json.dumps(describe(), indent=2))
