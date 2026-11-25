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
    python3 scripts/mission/make_queue.py journal        # E1-E5, 440 runs, tag j1 (see below);
        # freeze first: python3 scripts/mission/freeze.py make journal
    python3 scripts/mission/make_queue.py journal_smoke  # 6 x 5 min, hilly, smoke seed
"""
import sys
from pathlib import Path

QUEUE = Path.home() / "sar_queue"
EVAL_SEEDS = [1794100001 + i for i in range(5)]       # evaluation (paired across arms)
EXPLORE_SEEDS = [1794200001 + i for i in range(30)]   # training data only, never evaluated
# Journal (23 Nov): fresh seeds, never used for training, tuning or the
# conference evaluation, so the frozen AI is evaluated on unseen missions.
JOURNAL_SEEDS = [1794300001 + i for i in range(10)]
JOURNAL_ARMS = ["centroid", "centroid_mh", "ai_offline", "ai"]        # B1, B2, AI-Offline, AI-Full
JOURNAL_SMOKE_SEED = 1794399999
LOWO_WORLD = {"rural": "rural", "hilly": "hilly", "urban": "urban", "damaged0": "urban", "damaged10": "urban",
              "damaged20": "urban", "damaged30": "urban", "forest": "forest"}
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
# Evaluated conditions (15 Nov 22:00): damaged10/20 dropped; collapsed buildings
# now use the low-loss wall model, so 0 dB (reachable) and 30 dB (not) bracket
# the rubble effect. Exploration keeps all 8 for training variety.
EVAL_CONDITIONS = [c for c in CONDITIONS if c[0] not in ("damaged10", "damaged20")]


# Run-set version (15 Nov): v2 = after the UE-recovery fix and the link-budget
# calibration (docs/UE_RECOVERY_DIAGNOSIS_20261115.md). Pre-fix runs (no tag)
# are never pooled with v2; the tag also keeps v2 logs from overwriting them.
VERSION = "v3"   # v3 (15 Nov 18:00): thermal count fix, UE RLC cap, priority outside UL cap, PX4 recovery, explore midhaul guard
PHASE = None   # set in main(): each phase has its own queue, ~/sar_queue/<phase>/pending


def job(prio, cond, policy, seed, duration=1200, split="cudu", tag="", version=None):
    name, world, mission, rubble = cond
    run_id = f"g3_{name}_{policy}{tag}_{version or VERSION}_s{seed}"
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
            for ci, c in enumerate(EVAL_CONDITIONS):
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
            for ci, c in enumerate(EVAL_CONDITIONS):
                job(f"3{si}{ci}", c, "ai", seed); n += 1
    elif phase == "ablation":
        conds = [c for c in CONDITIONS if c[0] in ("hilly", "urban", "damaged30")]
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
    elif phase in ("journal", "journal_smoke"):
        # Journal campaign (23 Nov), one frozen queue, experiments in order:
        #   E1 B1, B2, AI-Offline, AI-Full x 6 conditions x 10 seeds        (240)
        #   E2 AI-Full with the held-out-world model (ai_lowo), same        ( 60)
        #   E3 B1, B2, AI-Full at 10 and 20 dB rubble x 10 seeds           ( 60)
        #   E4 oracle x 6 conditions x 10 seeds                            ( 60)
        #   E5 B2, AI-Full, robot antenna 0.15 / 1.0 m, hilly, seeds 1-5   ( 20)
        # (E6, slicing, needs a different stack configuration: own phase later)
        byname = {c[0]: c for c in CONDITIONS}

        def extra(f, **kv):
            f.write_text(f.read_text() + "".join(f"{k}={v}\n" for k, v in kv.items()))

        def lowo(c):
            return f"scripts/ai/lowo/model_lowo_{LOWO_WORLD[c[0]]}.txt"
        if phase == "journal_smoke":
            h, sd = byname["hilly"], JOURNAL_SMOKE_SEED
            for i, pol in enumerate(JOURNAL_ARMS):
                job(f"0{i}", h, pol, sd, duration=300, version="j1smoke"); n += 1
            extra(job("04", h, "ai_lowo", sd, duration=300, version="j1smoke"), AI_MODEL=lowo(h)); n += 1
            extra(job("05", h, "centroid_mh", sd, duration=300, tag="_ant100", version="j1smoke"), UE_ANT_M="1.0"); n += 1
        else:
            conds = EVAL_CONDITIONS
            for si, seed in enumerate(JOURNAL_SEEDS):                       # E1, Latin-square arm order
                for ci, c in enumerate(conds):
                    k = (si + ci) % len(JOURNAL_ARMS)
                    for ai_, pol in enumerate(JOURNAL_ARMS[k:] + JOURNAL_ARMS[:k]):
                        job(f"1{si:02d}{ci}{ai_}", c, pol, seed, version="j1"); n += 1
            for si, seed in enumerate(JOURNAL_SEEDS):                       # E2
                for ci, c in enumerate(conds):
                    extra(job(f"2{si:02d}{ci}", c, "ai_lowo", seed, version="j1"), AI_MODEL=lowo(c)); n += 1
            arms3 = ["centroid", "centroid_mh", "ai"]                        # E3
            for si, seed in enumerate(JOURNAL_SEEDS):
                for ci, c in enumerate([byname["damaged10"], byname["damaged20"]]):
                    k = (si + ci) % 3
                    for ai_, pol in enumerate(arms3[k:] + arms3[:k]):
                        job(f"3{si:02d}{ci}{ai_}", c, pol, seed, version="j1"); n += 1
            for si, seed in enumerate(JOURNAL_SEEDS):                       # E4
                for ci, c in enumerate(conds):
                    job(f"4{si:02d}{ci}", c, "oracle", seed, version="j1"); n += 1
            for si, seed in enumerate(JOURNAL_SEEDS[:5]):                   # E5
                for hi, (h, tag) in enumerate((("0.15", "_ant015"), ("1.0", "_ant100"))):
                    for ai_, pol in enumerate(["centroid_mh", "ai"] if (si + hi) % 2 == 0 else ["ai", "centroid_mh"]):
                        extra(job(f"5{si:02d}{hi}{ai_}", byname["hilly"], pol, seed, tag=tag, version="j1"),
                              UE_ANT_M=h); n += 1
    else:
        print(__doc__); sys.exit(1)
    print(f"{phase}: {n} jobs -> {QUEUE / phase / 'pending'}")


if __name__ == "__main__":
    main()
