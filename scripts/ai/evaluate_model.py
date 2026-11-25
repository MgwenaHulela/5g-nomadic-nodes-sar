#!/usr/bin/env python3
"""Leave-one-terrain-out evaluation of the offline readiness model, with baselines.

Read-only on the logs. For each held-out terrain, trains on the other terrains
with train.py's exact samples, filters and LightGBM settings, and compares:
  full        all features (the deployed model)
  persistence score = ready_now (robot ready in 20 s iff ready now)
  kpi_only    measured KPIs + ready_now, no UAV/robot geometry
  geom_only   geometry only (current and candidate UAV position vs robot)
Metrics: AUC, Brier score, accuracy at 0.5; plus AUC on the "change" subset
(samples whose readiness in 20 s differs from now), where placement matters.

    TRAIN_VERSION=v3 python3 scripts/ai/evaluate_model.py [OUT_JSON]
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
import train  # noqa: E402

GEOM = ["d2_cur", "d3_cur", "elev_cur", "d2_cand", "d3_cand", "elev_cand", "cand_h_above_robot"]


def load():
    excl = train.excluded_runs()
    rows, nruns = [], {}
    for d in ("logs/stacks/s1", "logs/stacks/s2"):
        for js in glob.glob(str(HERE.parents[1] / d / "mission_*.json")):
            meta = json.load(open(js))
            if (meta.get("policy") != "explore" or f"_{os.environ.get('TRAIN_VERSION', 'v3')}_" not in meta.get("run_id", "")
                    or meta.get("run_id") in excl):
                continue
            csvp = js[:-5] + ".csv"
            if Path(csvp).exists():
                r = train.samples(csvp, meta)
                rows += r
                if r:
                    t = r[0]["terrain"]
                    nruns[t] = nruns.get(t, 0) + 1
    return pd.DataFrame(rows), nruns


def main():
    import lightgbm as lgb
    from sklearn.metrics import roc_auc_score, brier_score_loss
    df, nruns = load()
    feats = [c for c in df.columns if c not in ("label", "terrain") + train.DROP_FEATURES]
    sets = {"full": feats, "kpi_only": [f for f in feats if f not in GEOM], "geom_only": GEOM}
    params = dict(n_estimators=300, learning_rate=0.05, num_leaves=31, min_child_samples=50,
                  subsample=0.8, colsample_bytree=0.8, verbose=-1)
    out = {"n": len(df), "pos_rate": round(float(df.label.mean()), 3), "runs_per_terrain": nruns, "terrains": {}}
    for ter in sorted(df.terrain.unique()):
        tr, te = df[df.terrain != ter], df[df.terrain == ter]
        if te.label.nunique() < 2:
            continue
        y = te.label.values
        chg = (te.ready_now.values > 0.5).astype(int) != y
        res = {"n": int(len(te)), "pos_rate": round(float(y.mean()), 3), "change_share": round(float(chg.mean()), 3)}
        scores = {"persistence": te.ready_now.values.clip(0, 1)}
        for name, fs in sets.items():
            m = lgb.LGBMClassifier(**params).fit(tr[fs], tr.label)
            scores[name] = m.predict_proba(te[fs])[:, 1]
        for name, p in scores.items():
            r = {"auc": round(float(roc_auc_score(y, p)), 3), "brier": round(float(brier_score_loss(y, p)), 3),
                 "acc": round(float(((p >= 0.5) == y).mean()), 3)}
            if chg.sum() > 20 and len(set(y[chg])) == 2:
                r["auc_change"] = round(float(roc_auc_score(y[chg], p[chg])), 3)
            res[name] = r
        out["terrains"][ter] = res
    full = lgb.LGBMClassifier(**params).fit(df[feats], df.label)
    imp = full.booster_.feature_importance("gain")
    out["importance_gain_pct"] = {f: round(100 * float(v) / imp.sum(), 1)
                                  for f, v in sorted(zip(feats, imp), key=lambda x: -x[1])}
    s = json.dumps(out, indent=1)
    if len(sys.argv) > 1:
        Path(sys.argv[1]).write_text(s)
    print(s)


if __name__ == "__main__":
    main()
