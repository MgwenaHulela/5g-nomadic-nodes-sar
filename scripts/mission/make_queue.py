#!/usr/bin/env python3
"""Enqueue the runs of one experiment phase (design doc, decided 14 Nov).

Each run = one job file in QUEUE/pending/ (KEY=VALUE lines). Workers in the
stacks (worker.sh) claim jobs in file-name order, so the name sets priority
and interleaving: within a seed, arms and conditions are interleaved so no
arm is confounded with time of day or stack drift.

Conditions (8): rural, hilly, urban, damaged at 0/10/20/30 dB, forest.

    python3 scripts/mission/make_queue.py baseline    # B0 hover + B1 centroid, 5 seeds
    python3 scripts/mission/make_queue.py explore     # training data (own seeds)
    python3 scripts/mission/make_queue.py ai          # AI arm, same 5 seeds
    python3 scripts/mission/make_queue.py ablation    # AI offline-only / online-only
    python3 scripts/mission/make_queue.py oracle      # optional
    python3 scripts/mission/make_queue.py mono        # optional: single gNB, B0 + AI
    python3 scripts/mission/make_queue.py smoke       # 1 short run per condition
"""
import sys
from pathlib import Path

QUEUE = Path.home() / "sar_queue"
EVAL_SEEDS = [1794100001 + i for i in range(5)]       # evaluation (paired across arms)
EXPLORE_SEEDS = [1794200001 + i for i in range(30)]   # training data only, never evaluated
CONDITIONS = [  # name, world, mission, rubble dB
    ("rural", "sar_g3_rural", "sweep", 0),
    ("hilly", "sar_g3_hilly", "sweep", 0),
    ("urban", "sar_g3_urban", "streets", 0),
    ("damaged0", "sar_g3_urban", "damaged", 0),
    ("damaged10", "sar_g3_urban", "damaged", 10),
    ("damaged20", "sar_g3_urban", "damaged", 20),
    ("damaged30", "sar_g3_urban", "damaged", 30),
    ("forest", "sar_g3_forest", "sweep", 0),
]


# Run-set version (15 Nov): v2 = after the UE-recovery fix and the link-budget
# calibration (docs/UE_RECOVERY_DIAGNOSIS_20261115.md). Pre-fix runs (no tag)
# are never pooled with v2; the tag also keeps v2 logs from overwriting them.
VERSION = "v2"
PHASE = None   # set in main(): each phase has its own queue, ~/sar_queue/<phase>/pending


def job(prio, cond, policy, seed, duration=1200, split="cudu", tag=""):
    name, world, mission, rubble = cond
    run_id = f"g3_{name}_{policy}{tag}_{VERSION}_s{seed}"
    body = (f"RUN_ID={run_id}\nWORLD={world}\nMISSION={mission}\nPOLICY={policy}\nSEED={seed}\n"
            f"RUBBLE_DB={rubble}\nDURATION={duration}\nSPLIT={split}\nCOND={name}\n")
    (QUEUE / PHASE / "pending").mkdir(parents=True, exist_ok=True)
    f = QUEUE / PHASE / "pending" / f"{prio}_{run_id}.job"
    f.write_text(body)
    return f


def main():
    global PHASE
    phase = PHASE = sys.argv[1] if len(sys.argv) > 1 else ""
    n = 0
    if phase == "smoke":
        for i, c in enumerate(CONDITIONS):
            job(f"0{i}", c, "hover", 1, duration=300); n += 1
    elif phase == "baseline":
        for si, seed in enumerate(EVAL_SEEDS):
            for ci, c in enumerate(CONDITIONS):
                for ai, pol in enumerate(["hover", "centroid"] if (si + ci) % 2 == 0 else ["centroid", "hover"]):
                    job(f"1{si}{ci}{ai}", c, pol, seed); n += 1
    elif phase == "explore":
        # 10 h: 30 runs x 20 min, spread over the terrains (urban streets and
        # damaged mixed; rubble levels varied so the model sees all of them)
        conds = [CONDITIONS[i % len(CONDITIONS)] for i in range(30)]
        for i, (c, seed) in enumerate(zip(conds, EXPLORE_SEEDS)):
            job(f"2{i:02d}", c, "explore", seed); n += 1
    elif phase == "ai":
        for si, seed in enumerate(EVAL_SEEDS):
            for ci, c in enumerate(CONDITIONS):
                job(f"3{si}{ci}", c, "ai", seed); n += 1
    elif phase == "ablation":
        conds = [CONDITIONS[1], CONDITIONS[2], CONDITIONS[6]]          # hilly, urban, damaged30
        for si, seed in enumerate(EVAL_SEEDS):
            for ci, c in enumerate(conds):
                for pol in ("ai_offline", "ai_online"):
                    job(f"4{si}{ci}{pol[3]}", c, pol, seed); n += 1
    elif phase == "oracle":
        conds = [c for c in CONDITIONS if c[0] not in ("damaged10", "damaged20")]
        for si, seed in enumerate(EVAL_SEEDS):
            for ci, c in enumerate(conds):
                job(f"5{si}{ci}", c, "oracle", seed); n += 1
    elif phase == "mono":
        conds = [CONDITIONS[1], CONDITIONS[2]]
        for si, seed in enumerate(EVAL_SEEDS):
            for ci, c in enumerate(conds):
                for pol in ("hover", "ai"):
                    job(f"6{si}{ci}{pol[0]}", c, pol, seed, split="mono", tag="_mono"); n += 1
    else:
        print(__doc__); sys.exit(1)
    print(f"{phase}: {n} jobs -> {QUEUE / phase / 'pending'}")


if __name__ == "__main__":
    main()
