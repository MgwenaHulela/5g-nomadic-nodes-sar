#!/usr/bin/env python3
"""Train the offline readiness model on exploration runs (policy=explore).

For every robot and second t of every exploration run, with the UAV's
position at t (current) and at t + HORIZON_S (where it actually went):
features = features.robot_features(current, later position, robot at t,
KPIs at t); label = that robot duty-ready at t + HORIZON_S.

Model: LightGBM classifier. Validation: leave-one-TERRAIN-out (the AI is
always tested on a terrain it did not train on); the terrain name is used
only to split, never as a feature. Writes scripts/ai/model.txt (+ a JSON
report next to it).

    python3 scripts/ai/train.py logs/stacks/s1 logs/stacks/s2
"""
import glob
import json
import os
import sys
from pathlib import Path

import numpy as np
import pandas as pd

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from features import robot_features, HORIZON_S          # noqa: E402

ROBOTS = ["alpha", "bravo", "charlie", "delta"]
# Features of the MOVE itself are not used (16 Nov 23:10, model B): in the
# exploration flights they encode the fixed 45 s waypoint schedule, not
# coverage, and made the UAV hop between candidates (held-out AUC unchanged
# within 0.01 without them; scripts/ai/model_eval_v3_19feat_20261116.json).
DROP_FEATURES = ("move_m", "delev", "d3_ratio_db")
KPI_COLS = ["c2_deliv_pct", "c2_p95_ms", "c2_dl_p95_ms", "telem_aoi_ms", "vid_mbps", "duty_ready",
            "mac_ul_snr_db", "mac_ul_bler", "mac_ul_mcs", "mac_cqi", "mac_ph_db", "mac_ul_retx_share"]


def samples(csv_path, meta):
    d = pd.read_csv(csv_path, low_memory=False)
    d = d[d.t_s > meta.get("warmup_s", 20)].reset_index(drop=True)
    t = d.t_s.values
    rows = []
    for i in range(len(d)):
        j = np.searchsorted(t, t[i] + HORIZON_S)
        if j >= len(d) or abs(t[j] - t[i] - HORIZON_S) > 2:
            continue
        cur = (d.uav_x[i], d.uav_y[i], d.uav_z[i])
        nxt = (d.uav_x[j], d.uav_y[j], d.uav_z[j])
        if any(pd.isna(v) for v in cur + nxt):
            continue
        for r in ROBOTS:
            rob = (d[f"{r}_x"][i], d[f"{r}_y"][i], d[f"{r}_z"][i])
            if any(pd.isna(v) for v in rob):
                continue
            kpi = {c: d[f"{r}_{c}"][i] if f"{r}_{c}" in d else None for c in KPI_COLS}
            kpi = {c: (None if pd.isna(v) else v) for c, v in kpi.items()}
            f = robot_features(cur, nxt, rob, kpi)
            f["label"] = int(d[f"{r}_duty_ready"][j] == 1)
            f["terrain"] = meta["world"] + ("_dmg" if meta["mission"] == "damaged" else "")
            rows.append(f)
    return rows



def excluded_runs():
    """Run IDs listed in scripts/mission/excluded_runs.txt (bad runs, logs kept)."""
    p = os.path.join(os.path.dirname(os.path.abspath(__file__)), "../mission/excluded_runs.txt")
    try:
        return {l.strip() for l in open(p) if l.strip() and not l.startswith("#")}
    except OSError:
        return set()


def main():
    excl = excluded_runs()
    dirs = sys.argv[1:] or ["logs/stacks/s1", "logs/stacks/s2"]
    rows = []
    for d in dirs:
        for js in glob.glob(f"{d}/mission_*.json"):
            meta = json.load(open(js))
            if (meta.get("policy") != "explore" or f"_{os.environ.get('TRAIN_VERSION', 'v3')}_" not in meta.get("run_id", "")
                    or meta.get("run_id") in excl):
                continue                      # v2 only: pre-fix runs are never pooled (15 Nov)
            csvp = js[:-5] + ".csv"
            if Path(csvp).exists():
                rows += samples(csvp, meta)
    if not rows:
        sys.exit("no exploration data found")
    df = pd.DataFrame(rows)
    feats = [c for c in df.columns if c not in ("label", "terrain") + DROP_FEATURES]
    import lightgbm as lgb
    from sklearn.metrics import roc_auc_score
    params = dict(n_estimators=300, learning_rate=0.05, num_leaves=31, min_child_samples=50,
                  subsample=0.8, colsample_bytree=0.8, verbose=-1)
    report = {"n": len(df), "pos_rate": float(df.label.mean()), "features": feats, "lot": {}}
    for ter in sorted(df.terrain.unique()):
        tr, te = df[df.terrain != ter], df[df.terrain == ter]
        if te.label.nunique() < 2 or tr.label.nunique() < 2:
            continue
        m = lgb.LGBMClassifier(**params).fit(tr[feats], tr.label)
        report["lot"][ter] = round(float(roc_auc_score(te.label, m.predict_proba(te[feats])[:, 1])), 3)
    m = lgb.LGBMClassifier(**params).fit(df[feats], df.label)
    m.booster_.save_model(str(HERE / "model.txt"))
    report["worst_lot_auc"] = min(report["lot"].values()) if report["lot"] else None
    (HERE / "model_report.json").write_text(json.dumps(report, indent=1))
    print(json.dumps({k: v for k, v in report.items() if k != "features"}, indent=1))


if __name__ == "__main__":
    main()
