#!/usr/bin/env python3
"""Freeze the code, model and worlds of an evaluation campaign (23 Nov 2026).

Training and tuning stop before evaluation: `make` records the SHA-256 of
every file that decides what a mission does (placement policies and the
model, the mission runner, the channel, midhaul and UE-recovery code, the
stack scripts, the worlds, the OAI binaries). worker.sh runs `check` before
every job of a phase that has a FREEZE file and refuses the job
(FREEZE_MISMATCH) if anything changed, so no run of the campaign can use a
different model or a re-tuned policy.

    python3 scripts/mission/freeze.py make journal     # ~/sar_queue/journal/FREEZE.json
    python3 scripts/mission/freeze.py check journal    # exit 0 = unchanged
"""
import glob
import hashlib
import json
import sys
from datetime import datetime, timezone
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
QUEUE = Path.home() / "sar_queue"
OAI = Path.home() / "openairinterface5g/cmake_targets/ran_build/build"
FILES = [
    # placement: policies, model, features (training is frozen with the model)
    "scripts/ai/ai_policy.py", "scripts/ai/features.py", "scripts/ai/model.txt",
    "scripts/ai/model_report.json", "scripts/ai/train.py", "scripts/ai/train_lowo.py",
    # mission, metrics, runner helpers
    "scripts/mission/mission_runner.py", "scripts/mission/c2_probe.py", "scripts/mission/mac_stats.py",
    "scripts/mission/worker.sh", "scripts/mission/make_queue.py", "scripts/mission/freeze.py",
    "scripts/auto_patrol.py", "scripts/sensor_streams.py", "scripts/video_streams.py",
    "scripts/fast_radio_sampler.py", "scripts/adaptive_uplink_cap.py", "scripts/site_ground.py",
    "scripts/kinematic_ground.py", "scripts/uav_px4_client.py", "scripts/uav_px4.py", "scripts/run_setup.py",
    # channel, midhaul, UE recovery
    "channel_bridge.py", "scripts/g3_channel.py", "scripts/channel3gpp.py", "scripts/midhaul.py",
    "scripts/midhaul_shaper.py", "scripts/f1_delay.sh", "scripts/sync_assist.py", "scripts/world_geom.py",
    # stack
    "start_full_stack.sh", "restart_ran.sh", "scripts/cpu_pin.env", "scripts/robots.env",
    "traces/mobdrone_lad.ladder.json",
]
GLOBS = ["scripts/ai/lowo/*", "scripts/mission/oracle_policy.py", "worlds/g3/*/world_meta.json", "worlds/g3/*/*.sdf", "worlds/g3/*/site.json",
         "worlds/g3/*/ground_grid.npy", "scripts/sensors/*.py", "scripts/video/*.py"]
EXTERNAL = [OAI / "nr-softmodem", OAI / "nr-uesoftmodem", OAI / "librfsimulator.so"]


def sha(p):
    h = hashlib.sha256()
    with open(p, "rb") as f:
        for b in iter(lambda: f.read(1 << 20), b""):
            h.update(b)
    return h.hexdigest()


def manifest():
    out, missing = {}, []
    names = list(FILES) + sorted({str(Path(g).relative_to(REPO)) for pat in GLOBS
                                  for g in glob.glob(str(REPO / pat))})
    for n in names:
        p = REPO / n
        (out.__setitem__(n, sha(p)) if p.is_file() else missing.append(n))
    for p in EXTERNAL:
        (out.__setitem__(str(p), sha(p)) if p.is_file() else missing.append(str(p)))
    return out, missing


def main():
    if len(sys.argv) != 3 or sys.argv[1] not in ("make", "check"):
        sys.exit(__doc__)
    phase = sys.argv[2]
    f = QUEUE / phase / "FREEZE.json"
    cur, missing = manifest()
    if sys.argv[1] == "make":
        f.parent.mkdir(parents=True, exist_ok=True)
        f.write_text(json.dumps({"frozen_utc": datetime.now(timezone.utc).isoformat(),
                                 "missing": missing, "sha256": cur}, indent=1))
        print(f"frozen {len(cur)} files -> {f}" + (f"; missing: {missing}" if missing else ""))
        return
    ref = json.loads(f.read_text())["sha256"]
    bad = [n for n in sorted(set(ref) | set(cur)) if ref.get(n) != cur.get(n)]
    if bad:
        print("FREEZE_MISMATCH: " + ", ".join(bad[:10]) + (" ..." if len(bad) > 10 else ""))
        sys.exit(1)
    print(f"freeze ok ({len(ref)} files)")


if __name__ == "__main__":
    main()
