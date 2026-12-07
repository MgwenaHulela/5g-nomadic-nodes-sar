# Model card: terrain-blind readiness model (frozen for journal campaign j1)

Generated 30 Nov 2026 from `scripts/ai/model_report.json`, `model_eval_v3_19feat_20261116.json`
(held-out terrain evaluation, 19-feature model), `model_eval_v3_20261116.json` (persistence
baseline, runs per terrain), `model_eval_v3_20261116_stratified.json` (feature-group ablation,
run on the earlier 22-feature model), `lowo/*_report.json`, and the j1 decision logs
(`logs/stacks/s*/ai_<run>.csv`).

## 1. Task
For one robot at time t and one candidate UAV position, predict whether the robot will be
**duty-ready 20 s later** (H = 20 s) if the UAV is at that position. Binary classification.

## 2. Model
| Item | Value |
|---|---|
| Algorithm | LightGBM gradient-boosted trees (binary) |
| Trees | 300 |
| Learning rate | 0.05 |
| Leaves per tree | 31 |
| Min samples per leaf | 50 |
| Feature subsampling | 0.8 (active) |
| Row bagging | configured 0.8 but **inactive** (`bagging_freq` = 0 in model.txt) |
| Class weighting / regularisation | none / L1 = L2 = 0 |
| Tuning | none (defaults chosen before evaluation) |
| File | `scripts/ai/model.txt`, SHA-256 `05867ba5…6028` (frozen in FREEZE.json) |

## 3. Training data
| Item | Value |
|---|---|
| Source | 40 exploration missions (policy `explore`, v3 setup), 20 min each |
| Missions per world | damaged urban 17, hilly 7, forest 6, urban 6, rural 4 |
| Samples | 185 600 robot-seconds (after 20 s warm-up, future UAV position known) |
| Positive rate (ready in 20 s) | 66.3 % |
| Exploration | UAV flew to positions around the team on a fixed schedule (random offsets and heights) |
| Seeds | disjoint from the j1 evaluation seeds (1794300001–10) |

## 4. Features (19, terrain-blind)
- **Geometry (7):** horizontal distance, 3-D distance and elevation angle UAV→robot, at the
  current and at the candidate position; candidate height above the robot.
- **Radio, from the DU MAC (6):** uplink SNR, uplink BLER, uplink MCS, CQI, power headroom,
  uplink retransmission share.
- **Service (6):** C2 delivery %, C2 p95 delay, C2 downlink p95 delay, telemetry age of
  information, video rate, ready now (0/1).
- **Forbidden (enforced in `features.py`):** path loss, computed RSRP, LoS, terrain, world,
  building, O2I, diffraction, vegetation, canopy, shadowing.
- Removed before freezing: 3 "move" features (move length, elevation change, free-space
  change). They encoded the exploration schedule, not coverage; held-out AUC unchanged
  within 0.01 without them.

## 5. Feature importance (share of total split gain)
| Feature | Gain % |
|---|---|
| video rate | 60.2 |
| ready now | 12.9 |
| uplink MCS | 7.0 |
| candidate elevation angle | 3.3 |
| C2 downlink p95 delay | 2.8 |
| C2 p95 delay | 2.1 |
| candidate height above robot | 1.5 |
| C2 delivery | 1.4 |
| current elevation angle | 1.3 |
| candidate 2-D distance | 1.1 |
| current 2-D distance | 1.0 |
| uplink BLER | 1.0 |
| current 3-D distance | 1.0 |
| telemetry AoI | 1.0 |
| CQI | 0.8 |
| uplink retx share | 0.8 |
| candidate 3-D distance | 0.7 |
| uplink SNR | 0.3 |
| power headroom | 0.1 |

Groups: service ≈ 80 %, geometry ≈ 10 %, radio ≈ 10 %.

## 6. Accuracy on a terrain left out of training (leave-one-terrain-out)
Persistence = "ready now ⇒ ready in 20 s".

| Held-out terrain | n | Ready rate | AUC pers. | AUC model | Brier pers. | Brier model | Acc. pers. | Acc. model | AUC, ready now | AUC, not ready now |
|---|---|---|---|---|---|---|---|---|---|---|
| Rural | 18 560 | 96.9 % | 0.560 | **0.595** | 0.054 | **0.039** | 0.946 | **0.965** | 0.554 | 0.745 |
| Hilly | 32 480 | 83.8 % | 0.777 | **0.834** | 0.120 | **0.090** | 0.880 | **0.887** | 0.616 | 0.925 |
| Urban | 27 840 | 77.9 % | 0.792 | **0.883** | 0.142 | **0.088** | 0.858 | **0.891** | 0.720 | 0.920 |
| Damaged urban | 78 880 | 48.9 % | 0.868 | **0.944** | 0.132 | **0.085** | 0.868 | **0.891** | 0.708 | 0.965 |
| Forest | 27 840 | 63.2 % | 0.811 | **0.926** | 0.174 | **0.095** | 0.826 | **0.866** | 0.801 | 0.940 |

Better than persistence on every terrain and every measure. Worst held-out AUC: rural 0.595
(97 % of samples ready, little to predict).

## 7. Which inputs matter: feature-group ablation (AUC; earlier 22-feature model)
| Terrain | Ready now? | n | Full | KPI only | Geometry only |
|---|---|---|---|---|---|
| Forest | yes | 17 802 | 0.801 | 0.744 | 0.771 |
| Forest | no | 10 038 | 0.940 | 0.936 | 0.682 |
| Hilly | yes | 27 274 | 0.627 | 0.671 | 0.558 |
| Hilly | no | 5 206 | 0.926 | 0.917 | 0.711 |
| Rural | yes | 17 978 | 0.563 | 0.553 | 0.580 |
| Rural | no | 582 | 0.735 | 0.771 | 0.420 |
| Urban | yes | 21 743 | 0.730 | 0.591 | 0.736 |
| Urban | no | 6 097 | 0.923 | 0.923 | 0.559 |
| Damaged urban | yes | 39 346 | 0.701 | 0.618 | 0.675 |
| Damaged urban | no | 39 534 | 0.965 | 0.963 | 0.573 |

Recovery (robot not ready now) is predicted from the KPIs; for robots that are ready now, the
geometry is what tells the model where a failure can be prevented (forest, urban, damaged).

## 8. Held-out-world models used in E2 (AI-LOWO)
| Held-out world | Training samples | Held-out samples | Held-out AUC |
|---|---|---|---|
| Rural | 167 040 | 18 560 | 0.595 |
| Hilly | 153 120 | 32 480 | 0.834 |
| Urban (incl. damaged) | 78 880 | 106 720 | 0.925 |
| Forest | 157 760 | 27 840 | 0.926 |

Same hyperparameters and features; `train_lowo.py` reproduces `model.txt` exactly when no
world is held out.

## 9. How the model is used (controller)
| Item | Value |
|---|---|
| Decision period | 15 s |
| Candidates | 7×7 grid, ±90 m in 30 m steps around the team centroid × {30, 45, 60, 80} m AGL + stay (197) |
| Score | mean predicted readiness + 0.5 × worst robot's + GP mean + 0.15 × GP std − 0.03 per 100 m moved |
| Hysteresis | move only if the score beats staying by ≥ 0.03 |
| Online GP (AI-Full) | RBF over (dx, dy, AGL), length scales 60/60/25 m, signal var 0.1, noise 0.02, fixed |
| Midhaul guard | measured SNR + free-space change ≥ 18 dB; ≥ 40 m from measured bad spots; retreat to last ≥ 22 dB point |
| Decision time (p95 per mission, median) | AI-Offline 42.5 ms, AI-Full 53.3 ms, AI-LOWO 48.3 ms |

## 10. Behaviour in the j1 campaign (decision logs)
| | AI-Full | AI-Offline | AI-LOWO |
|---|---|---|---|
| Decisions per mission | 76.0 | 77.6 | 75.2 |
| Decisions that move the UAV | 36.3 % | 18.7 % | 43.3 % |
| Mean move per decision | 26.8 m | 14.1 m | 34.2 m |
| Mean chosen height AGL | 67.1 m | 75.2 m | 66.5 m |
| Feasible candidates (of 197) | 193.5 | 196.7 | 193.3 |
| Mean GP correction / GP std | +0.02 / 0.19 | – | +0.02 / 0.19 |

AI-Full moves most in forest (51.7 % of decisions) and least in hilly terrain (20.1 %).
Chosen heights (AI-Full): 80 m in 57.7 % of decisions, 30 m 8.7 %, 45 m 8.5 %, 60 m 7.5 %
(the rest is "stay" at an intermediate height).

## 11. Outcome (journal campaign, AI-Full − B2, readiness R_all, 10 paired seeds)
Forest +28.0 [19.3, 38.1], hilly +25.1 [6.8, 45.8], urban +20.3 [8.4, 31.0] (established);
rural, damaged 0/10/20/30 dB not established. See `journal_report.txt`.

## 12. Known limitations
- Trained on emulation only (v3 setup); no field data.
- Rural predictions are weak (AUC 0.595), but there is little to gain there.
- The online GP adds movement without a measurable gain within 20 min.
- Ready-now AUC 0.55–0.80: preventing failures is harder than predicting recovery.
