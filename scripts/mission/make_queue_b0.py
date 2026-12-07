#!/usr/bin/env python3
"""Journal amendment A3 (1 Dec 2026): B0 hover baseline on the frozen j1 stack.

Adds the "do nothing" baseline that the journal campaign (E1-E5) left out:
policy `hover` (mission_runner.py: hold 40 m above home), the 8 j1
conditions x the 10 j1 seeds = 80 runs, paired with the existing j1 runs.

The frozen files (make_queue.py included) are not edited: this script reuses
make_queue.job() and the journal FREEZE.json is copied into the new phase, so
every B0 run is checked against the same 69 hashes as the j1 runs.

    python3 scripts/mission/make_queue_b0.py smoke   # 1 x 5 min, hilly, smoke seed
    python3 scripts/mission/make_queue_b0.py runs    # 80 x 20 min
"""
import json
import shutil
import sys
from datetime import datetime, timezone

import make_queue as mq

PHASES = {"smoke": "journal_b0_smoke", "runs": "journal_b0"}


def main():
    if len(sys.argv) != 2 or sys.argv[1] not in PHASES:
        sys.exit(__doc__)
    phase = mq.PHASE = PHASES[sys.argv[1]]
    (mq.QUEUE / phase / "pending").mkdir(parents=True, exist_ok=True)
    if any((mq.QUEUE / phase / "pending").glob("*.job")):
        sys.exit(f"{phase}: pending jobs already exist, not adding more")
    # same freeze as the j1 runs, with the amendment recorded
    ref = json.loads((mq.QUEUE / "journal" / "FREEZE.json").read_text())
    ref.setdefault("amendments", []).append({
        "utc": datetime.now(timezone.utc).isoformat(),
        "note": "A3: B0 hover baseline (80 runs, j1 seeds), queued by make_queue_b0.py; "
                "no frozen file changed"})
    (mq.QUEUE / phase / "FREEZE.json").write_text(json.dumps(ref, indent=1))
    byname = {c[0]: c for c in mq.CONDITIONS}
    n = 0
    if sys.argv[1] == "smoke":
        mq.job("00", byname["hilly"], "hover", mq.JOURNAL_SMOKE_SEED, duration=300, version="j1smoke"); n += 1
    else:
        # all 8 j1 conditions; seed-major order, conditions rotated per seed so
        # no condition is tied to one time of day or one stack
        conds = mq.EVAL_CONDITIONS + [byname["damaged10"], byname["damaged20"]]
        for si, seed in enumerate(mq.JOURNAL_SEEDS):
            k = si % len(conds)
            for ci, c in enumerate(conds[k:] + conds[:k]):
                mq.job(f"7{si:02d}{ci}", c, "hover", seed, version="j1"); n += 1
    print(f"{phase}: {n} jobs -> {mq.QUEUE / phase / 'pending'}")


if __name__ == "__main__":
    main()
