#!/usr/bin/env python3
"""Export the journal campaign's state for the online dashboard (25 Nov 2026).

Reads only (queue, worker logs, run summaries, hardware log) and writes four
small files to OUT (default paper/journal/dashboard/):

  progress.csv  one row per experiment: total, done, running, failed, pending,
                plus the snapshot time and the median minutes per run
  running.csv   the missions flying now (stack, run, minutes in)
  runs.csv      one row per valid finished run (verdict OK, not excluded)
  hw.csv        CPU / board temperature and load, one row per minute, last 12 h

    python3 scripts/mission/dashboard_export.py [OUT]
"""
import csv
import glob
import re
import sys
from datetime import datetime, timedelta
from pathlib import Path
from statistics import median

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / "scripts/mission"))
import journal_analyse as J                                    # noqa: E402

Q = Path.home() / "sar_queue/journal"
OUT = Path(sys.argv[1]) if len(sys.argv) > 1 else REPO / "paper/journal/dashboard"
EXPS = [("E1", "Main comparison: 4 policies x 6 conditions"),
        ("E2", "AI trained without the test world"),
        ("E3", "Rubble 10 / 20 dB: B1, B2, AI-Full"),
        ("E3b", "Rubble 10 / 20 dB: AI-Offline (added 25 Nov)"),
        ("E4", "Oracle upper bound"),
        ("E5", "Robot antenna 0.15 m / 1.0 m")]
ARM = {"centroid": "B1", "centroid_mh": "B2", "ai_offline": "AI-Offline", "ai": "AI-Full",
       "ai_lowo": "AI-LOWO", "oracle": "Oracle"}
COND = {"rural": "Rural", "hilly": "Hilly", "urban": "Urban", "forest": "Forest",
        "damaged0": "Damaged 0 dB", "damaged10": "Damaged 10 dB", "damaged20": "Damaged 20 dB",
        "damaged30": "Damaged 30 dB"}


def exp_of(jobname):
    n = re.sub(r"^s\d_", "", jobname).split("_")[0]
    if len(n) == 5 and n[0] == "6":       # rerun queued after E5 (29 Nov): 6 + original number
        n = n[1:]
    return "E3b" if n.startswith("35") and len(n) == 4 else f"E{n[0]}"


def run_minutes():
    """Minutes per run (bring-up + 20-min mission + checks) from the worker logs."""
    out = []
    for f in glob.glob(str(Path.home() / "sar_queue/worker_s*.log")):
        start = None
        for ln in open(f, errors="replace"):
            m = re.match(r"\[(\S+)\] \[s\d\] (===|  done:)", ln)
            if not m:
                continue
            t = datetime.strptime(m.group(1), "%Y-%m-%d_%H:%M:%S")
            if m.group(2) == "===":
                start = t
            elif start:
                d = (t - start).total_seconds() / 60
                if 20 < d < 40 and "_j1_" in ln + "_j1_":
                    out.append(d)
                start = None
    return round(median(out[-40:]), 1) if out else 23.5


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    now = datetime.now().astimezone()
    jobs = {st: [p.name for p in (Q / st).glob("*.job")] for st in ("pending", "running", "done", "failed")}
    ver = J.verdicts()
    mins = run_minutes()

    with open(OUT / "progress.csv", "w", newline="") as fh:
        w = csv.writer(fh)
        w.writerow(["experiment", "label", "total", "done", "running", "failed", "pending",
                    "snapshot_at", "minutes_per_run", "stacks"])
        for e, lab in EXPS:
            c = {st: sum(exp_of(j) == e for j in js) for st, js in jobs.items()}
            w.writerow([e, lab, sum(c.values()), c["done"], c["running"], c["failed"], c["pending"],
                        now.isoformat(timespec="seconds"), mins, 2])

    with open(OUT / "running.csv", "w", newline="") as fh:
        w = csv.writer(fh)
        w.writerow(["stack", "experiment", "condition", "policy", "seed", "minutes_in"])
        for j in sorted(jobs["running"]):
            kv = dict(ln.split("=", 1) for ln in (Q / "running" / j).read_text().splitlines() if "=" in ln)
            rid = kv.get("RUN_ID", "")
            log = Path.home() / f"sar_queue/worker_{j[:2]}.log"
            t0 = None
            for ln in open(log, errors="replace"):
                if f"=== {rid} " in ln:
                    t0 = datetime.strptime(ln[1:20], "%Y-%m-%d_%H:%M:%S").astimezone()
            arm = rid[len(f"g3_{kv.get('COND', '')}_"):rid.index("_j1_")] if "_j1_" in rid else ""
            w.writerow([j[:2].replace("s", "Stack "), exp_of(j), COND.get(kv.get("COND"), kv.get("COND")),
                        ARM.get(arm, arm), int(kv.get("SEED", 0)) - 1794300000,
                        round((now - t0).total_seconds() / 60, 1) if t0 else ""])

    df = J.load(str(REPO / "logs/stacks/s*/summary_g3_*_j1_s*.json"))
    done_jobs = {}
    for j in jobs["done"]:
        kv = dict(ln.split("=", 1) for ln in (Q / "done" / j).read_text().splitlines() if "=" in ln)
        done_jobs[kv.get("RUN_ID")] = (exp_of(j), kv.get("FINISHED", ""))
    cols = ["run_id", "experiment", "condition", "policy", "seed", "finished",
            "duty_ready_pct", "critical_ready_pct", "worst_robot_pct", "longest_outage_s",
            "midhaul_weak_s", "flown_m", "controller_p95_ms", "guard_trips"]
    with open(OUT / "runs.csv", "w", newline="") as fh:
        w = csv.writer(fh)
        w.writerow(cols)
        for _, r in df.sort_values("run_id").iterrows():
            if r.verdict != "OK" or r.excluded or r.uav_crash or r.run_id not in done_jobs:
                continue
            e, fin = done_jobs[r.run_id]
            w.writerow([r.run_id, e, COND.get(r.cond, r.cond), ARM.get(r.pol, r.pol), int(r.seed) - 1794300000,
                        fin.replace("_", " "), round(r.duty_all_pct, 1), round(r.crit_all_pct, 1),
                        round(r.duty_worst_robot_pct, 1), int(r.duty_max_outage_s), int(r.f1_s_below_18db),
                        round(r.flown_m), round(r.ctrl_compute_ms_p95, 1), int(r.ctrl_guard_trips)])

    rows, cut = [], now.replace(tzinfo=None) - timedelta(hours=12)
    for f in sorted(glob.glob(str(Path.home() / "sar_hwlog/hw_*.csv"))):
        for r in csv.DictReader(open(f)):
            t = datetime.strptime(r["time"], "%Y-%m-%d_%H:%M:%S")
            if t >= cut and t.second < 10:                    # one sample per minute
                board = max(int(r[f"board{i}_c"]) for i in range(1, 7))
                rows.append([t.astimezone().isoformat(timespec="seconds"), r["pkg_c"] or r["core_max_c"],
                             board, r["load1"]])
    with open(OUT / "hw.csv", "w", newline="") as fh:
        w = csv.writer(fh)
        w.writerow(["time", "cpu_c", "board_max_c", "load"])
        w.writerows(rows)
    print(f"{now:%F %T}: {len(df)} summaries -> {OUT} ({mins} min/run, {len(rows)} hw rows)")


if __name__ == "__main__":
    main()
