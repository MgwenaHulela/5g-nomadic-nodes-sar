#!/usr/bin/env python3
"""Leave-one-world-out models for the journal's E2 (23 Nov 2026).

Same data, features and LightGBM settings as train.py (imported, not
copied), but each model is trained WITHOUT one world and saved separately,
so the frozen scripts/ai/model.txt is never touched:

  scripts/ai/lowo/model_lowo_<world>.txt  (+ _report.json)
  worlds: rural, hilly, urban (urban streets AND damaged urban), forest

Before anything is written, the full model is retrained to memory and must
reproduce model.txt's predictions on the training data (max |dp| < 1e-9);
otherwise the recipe has drifted and the script stops.

    python3 scripts/ai/train_lowo.py logs/stacks/s1 logs/stacks/s2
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
import train as T                                              # noqa: E402

PARAMS = dict(n_estimators=300, learning_rate=0.05, num_leaves=31, min_child_samples=50,
              subsample=0.8, colsample_bytree=0.8, verbose=-1)          # = train.py main()
WORLD_OF = {"sar_g3_rural": "rural", "sar_g3_hilly": "hilly", "sar_g3_urban": "urban",
            "sar_g3_urban_dmg": "urban", "sar_g3_forest": "forest"}


def load(dirs):
    excl, rows = T.excluded_runs(), []
    for d in dirs:
        for js in glob.glob(f"{d}/mission_*.json"):
            meta = json.load(open(js))
            if (meta.get("policy") != "explore" or f"_{os.environ.get('TRAIN_VERSION', 'v3')}_" not in meta.get("run_id", "")
                    or meta.get("run_id") in excl):
                continue
            csvp = js[:-5] + ".csv"
            if Path(csvp).exists():
                rows += T.samples(csvp, meta)
    return pd.DataFrame(rows)


def main():
    import lightgbm as lgb
    from sklearn.metrics import roc_auc_score
    dirs = sys.argv[1:] or ["logs/stacks/s1", "logs/stacks/s2"]
    df = load(dirs)
    if df.empty:
        sys.exit("no exploration data found")
    feats = [c for c in df.columns if c not in ("label", "terrain") + T.DROP_FEATURES]
    ref_feats = json.loads((HERE / "model_report.json").read_text())["features"]
    if feats != ref_feats or len(df) != json.loads((HERE / "model_report.json").read_text())["n"]:
        sys.exit(f"data/features differ from the frozen model: n={len(df)}, feats={feats}")
    full = lgb.LGBMClassifier(**PARAMS).fit(df[feats], df.label)
    ref = lgb.Booster(model_file=str(HERE / "model.txt"))
    dp = np.abs(full.predict_proba(df[feats])[:, 1] - ref.predict(df[feats].values)).max()
    print(f"reproduction check: max |p_retrained - p_model.txt| = {dp:.2e} over {len(df)} samples")
    if dp > 1e-9:
        sys.exit("recipe does not reproduce model.txt: stop")
    out = HERE / "lowo"
    out.mkdir(exist_ok=True)
    df["world"] = df.terrain.map(WORLD_OF)
    for w in ("rural", "hilly", "urban", "forest"):
        tr, te = df[df.world != w], df[df.world == w]
        m = lgb.LGBMClassifier(**PARAMS).fit(tr[feats], tr.label)
        f = out / f"model_lowo_{w}.txt"
        m.booster_.save_model(str(f))
        auc = float(roc_auc_score(te.label, m.predict_proba(te[feats])[:, 1]))
        rep = {"held_out_world": w, "n_train": len(tr), "n_held_out": len(te), "features": feats,
               "held_out_auc": round(auc, 3), "params": PARAMS, "data_dirs": dirs}
        (out / f"model_lowo_{w}_report.json").write_text(json.dumps(rep, indent=1))
        print(f"{w:7s} train n={len(tr):6d}  held-out n={len(te):6d}  held-out AUC={auc:.3f}  -> {f.name}")


if __name__ == "__main__":
    main()
