# Methods reference for the journal campaign j1 (30 Nov 2026)

Answers the methodological questions that the result CSVs cannot settle. Every statement
cites the code or record it comes from (paths relative to the repository root).

---

## 1. Readiness model: training configuration, features, target

**Library / file.** LightGBM 4.7.0, binary objective, saved model `scripts/ai/model.txt`
(SHA-256 `05867ba5…6028`, frozen in `~/sar_queue/journal/FREEZE.json`). Training script
`scripts/ai/train.py` (`main()`), features `scripts/ai/features.py`.

**Hyperparameters as stored in `model.txt`** (authoritative; read back 30 Nov):

| Parameter | Value |
|---|---|
| num_iterations (trees) | 300 |
| learning_rate | 0.05 |
| num_leaves | 31 |
| max_depth | −1 (unlimited) |
| min_data_in_leaf | 50 |
| min_sum_hessian_in_leaf | 0.001 |
| feature_fraction | 0.8 (active) |
| bagging_fraction | 0.8 **but bagging_freq = 0 → row bagging inactive** |
| lambda_l1 / lambda_l2 | 0 / 0 |
| max_bin | 255 |
| is_unbalance | 0 (no class reweighting) |
| seed / deterministic | 0 / 0 |
| Tuning | none |

> Correction (30 Nov): earlier text said "0.8 row and feature subsampling". The scikit-learn
> wrapper was given `subsample=0.8` without `subsample_freq`, so LightGBM did not bag rows.
> Only feature subsampling was applied. The model and all results are unaffected; only the
> description changes.

**Prediction target (label).** `train.py: samples()`. For each logged second *t* (after the
20 s warm-up) of an exploration mission, find the row *j* with *t_j* = *t* + 20 s (±2 s).
For each robot: features use the robot's KPIs at *t*, the UAV position at *t* ("current")
and the UAV position at *t_j* ("candidate" = where the UAV actually was 20 s later);
label = the robot's logged `duty_ready` flag at *t_j*. Rows with missing positions are dropped.

**Features (19)** — `features.py: robot_features()`; names as in `model_report.json`:
`d2_cur, d3_cur, elev_cur` (UAV→robot horizontal distance, 3-D distance, elevation angle at
the current UAV position), `d2_cand, d3_cand, elev_cand` (same at the candidate),
`cand_h_above_robot`, `ul_snr_db, ul_bler, ul_mcs, cqi, ph_db, ul_retx` (DU MAC),
`c2_deliv, c2_p95, c2_dl_p95, aoi_ms, vid_mbps, ready_now` (service). Missing KPI values are
coded −1 (C2 p95 delays 2000 ms, AoI 60 000 ms, ready_now 0). The robot antenna offset is
not a feature. A `FORBIDDEN` list (path loss, computed RSRP, LoS, terrain, world, building,
O2I, diffraction, vegetation, canopy, shadow) is asserted on every feature name. Three move
features (`move_m, delev, d3_ratio_db`) are computed but dropped (`DROP_FEATURES`).

**Training data.** 40 exploration missions (`policy == explore`, run IDs containing `_v3_`,
not in `scripts/mission/excluded_runs.txt`): damaged urban 17, hilly 7, forest 6, urban 6,
rural 4; 185 600 samples, 66.3 % positive. Samples are seconds of the same missions and are
strongly autocorrelated; generalisation is therefore assessed across terrains (below), not by
random splits.

**Evaluation.** Leave-one-terrain-out (`train.py`, report `lot`; extended metrics in
`scripts/ai/model_eval_v3_19feat_20261116.json`): AUC, Brier, accuracy, AUC stratified by
ready-now. Persistence baseline from `model_eval_v3_20261116.json`. Feature-group ablation
(`..._stratified.json`) was run on the earlier 22-feature model and should be repeated for
the final model before being reported.

## 2. AI-LOWO: training/evaluation separation

`scripts/ai/train_lowo.py` trains one model per held-out world with the same data loader,
features and parameters as `train.py` (imported), excluding every sample of that world:

| Model file | World(s) excluded from training | Used for j1 conditions |
|---|---|---|
| `lowo/model_lowo_rural.txt` | rural | rural |
| `lowo/model_lowo_hilly.txt` | hilly | hilly |
| `lowo/model_lowo_urban.txt` | urban streets **and** damaged urban | urban, damaged 0/10/20/30 dB |
| `lowo/model_lowo_forest.txt` | forest | forest |

Mapping: `scripts/mission/make_queue.py`, `LOWO_WORLD`; passed per job as `AI_MODEL`, loaded by
`ai_policy.py: _model_path()` (fails if missing). Before saving, the script retrains the full
model in memory and requires it to reproduce `model.txt` predictions (max |Δp| < 1e−9).
Separation is therefore at the **world** level: the AI-LOWO controller in a condition has
never seen any sample from that world (the damaged conditions use a model trained without
any urban data). Evaluation seeds (1794300001–10) were never used for training or tuning by
any model.

## 3. Online adaptation and the decision process

`scripts/ai/ai_policy.py`, class `AiPolicy`, method `choose()`; called by the mission runner.

1. **Midhaul guard (every call).** If the measured midhaul SNR < 18 dB, remember the spot as
   bad and fly to the most recent position that measured ≥ 22 dB (≥ 5 m away, not near a bad
   spot); resume normal decisions when the SNR is ≥ 22 dB again (or ≥ 18 dB at the safe point).
   If a safe point still measures < 18 dB after 10 s, drop it and step further back.
2. **Decision every 15 s.** Candidates: team GPS centroid + offsets −90…90 m in 30 m steps
   (7 × 7) × heights {30, 45, 60, 80} m above local ground, plus the current position (197).
3. **Prior.** For every candidate and robot, the model gives *p_i*; candidate prior =
   mean_i *p_i* + 0.5 · min_i *p_i*.
4. **Online correction (AI-Full only).** A Gaussian process (scikit-learn,
   `0.1·RBF(length_scale=[60,60,25]) + White(0.02)`, `optimizer=None`, inputs = offset from the
   centroid (dx, dy) and height) is fitted to residuals *y_k* = (observed fraction of robots
   ready from 5 s after decision *k* until the next decision) − (model's mean predicted
   readiness at the chosen candidate). Fewer than 3 residuals → mean 0, std 0.3. Score bonus:
   GP mean + 0.15 · GP std (upper confidence bound). AI-Offline: GP off (mean 0, std 0).
5. **Movement cost** −0.03 per 100 m.
6. **Feasibility.** Candidate infeasible if measured midhaul SNR − (FSPL to candidate − FSPL
   now) at 5.8 GHz < 18 dB, or within 40 m (3-D) of a measured bad spot. Staying is always
   feasible.
7. **Hysteresis.** Move only if the best score exceeds staying by ≥ 0.03.

Inputs available to the policy: measured KPIs (`runner.last_kpi`), GPS positions, measured
midhaul SNR, ground elevation for height-above-ground targets. It never reads the channel log
or world geometry. Every decision is logged in `logs/stacks/s*/ai_<run>.csv`.

**B2** (`_b2()`): same guard and feasibility rule, nothing learned; target = centroid at 40 m
if feasible, else nearest feasible point on a 10 m grid (plus points on the straight path
towards the centroid), else stay.

## 4. Readiness thresholds

`scripts/mission/mission_runner.py`, `DUTY` and `CRITICAL` (lines ~105–114, 672–683).
Evaluated per robot per second:

| Requirement | Duty-ready | Critical-ready |
|---|---|---|
| C2 downlink (command reaching the robot) delivery, rolling 10 s | ≥ 99.9 % | ≥ 99.9 % |
| C2 downlink one-way p95 delay | ≤ 50 ms | ≤ 50 ms |
| Telemetry age of information | ≤ 1000 ms | ≤ 1000 ms |
| LiDAR delivery | ≥ 95 % | — |
| Thermal delivery | ≥ 95 % | — |
| Video goodput | ≥ 0.48 Mb/s | — |
| Video frames delivered | ≥ 95 % | — |

`R_all` = share of scored seconds (after 20 s warm-up) in which all four robots are ready.
Critical readiness was added for the journal campaign (23 Nov); its definition has not yet
been confirmed by the author and is reported as secondary only.

## 5. Statistics

`scripts/mission/journal_analyse.py`.

- Unit: the per-seed **paired difference** between two policies in one condition (same seed
  ⇒ same robot paths and shadowing). n = 10 pairs (E5: 5).
- **Percentile bootstrap** of the mean difference: 10 000 resamples with replacement over the
  seed-level differences; 2.5th and 97.5th percentiles. `numpy.random.default_rng(20261123)`,
  re-seeded identically for every contrast.
- **Established** ⇔ n ≥ 5 and the 95 % interval excludes 0. With fewer than 5 pairs, "too few".
- **Primary contrast** (fixed before the campaign): AI-Full − B2 in `R_all`, per condition.
  All other contrasts and metrics are secondary/exploratory.
- **Multiple comparisons: no correction.** The analysis evaluates 12 contrast types × up to
  12 metrics × 8 conditions. Only the primary family (8 conditions) should be read
  confirmatorily. A Holm correction on the primary family (e.g., from a paired sign-flip
  permutation test) is recommended before submission.
- The percentile bootstrap with n = 10 is known to under-cover slightly; intervals near zero
  should be read with care.

## 6. Oracle: assumptions and limitations

`scripts/mission/oracle_policy.py`.

- **Knows:** world geometry and the platform's channel model (deterministic part; shadowing
  excluded), the ground-station position, the midhaul model.
- **Does not know:** shadowing realisation, small-scale fading, the protocol stack's state
  (queues, HARQ, UE sync/recovery), traffic, or future robot positions.
- **Objective:** a heuristic — maximise the number of robots whose modelled uplink loss is in
  the range where the emulated UE holds the link (≤ 20 dB emulator loss); tie-break by the worst
  robot's loss, then by distance; reject candidates with modelled midhaul SNR < 18 dB; move
  only for a real improvement (≥ 3 dB on the worst robot or one more robot served).
- **Candidates:** over each robot, over the centroid, and on a 30 m grid covering the team
  ±30 m, at 40/70/100 m AGL; re-planned every 10 s. Decisions take seconds (p95 median
  8.5 s, up to ~36 s in forest), so it reacts more slowly than the learned loop.
- **Not an upper bound.** It is beaten by AI-Full at damaged 0 dB (−9.8 pp, CI [−18.6, −2.3])
  and damaged 30 dB (−1.3 pp), and not distinguishable in rural and urban terrain. It is a
  **map-aware reference** only. (The code docstring still says "upper bound"; the papers must not.)
- Two protocol faults stopped it from steering in its first runs; both were fixed (FREEZE
  amendments, 29 Nov) and every affected mission was rerun. All 60 analysed oracle missions
  have a live control loop.

## 7. Conference (NOMS, v3) vs journal (j1) datasets

| | Conference (v3) | Journal (j1) |
|---|---|---|
| Dates | 15–17 Nov 2026 | 23–30 Nov 2026 |
| Code state | uncommitted working tree between commits 5933709 (15 Nov) and 77de213 (25 Nov) | 77de213 + FREEZE (69 hashes, 2 oracle-only amendments) |
| Seeds | 1794100001–5 | 1794300001–10 (fresh) |
| Policies analysed | B0 hover, B1 centroid | B1, B2, AI-Offline, AI-Full, AI-LOWO, oracle |
| Conditions | 6 | 6 + rubble 10/20 dB + antenna 0.15/1.0 m |
| Missions analysed | 60 | 460 |
| Readiness definition | same `DUTY` thresholds | same; adds critical readiness |
| Model | — (AI held for the journal) | frozen 19-feature model trained on v3 exploration runs |

Platform (OAI CU/DU, Open5GS, PX4, channel and midhaul models, traffic, mapping, assist/watchdog/
RLC cap) is the same design. Changes between the two (commit 77de213): B2 policy and AI
midhaul-guard refinements in `ai_policy.py`; per-run summaries, critical readiness and
extended logs in `mission_runner.py`; rubble and antenna height made configurable in
`g3_channel.py` (defaults unchanged: 0.3 m, collapsed-building low-loss wall model). Because the
v3 code was not committed, byte-level identity of B1 between the two datasets cannot be shown;
**the datasets are never pooled**, and B1 appears in both only as a within-campaign baseline.

## 8. Network slicing

**Not implemented in either dataset.** All robot traffic uses one PDU session per UE on a single
default slice; the robot-side video shaper gives C2/telemetry/sensor traffic strict priority over
video at the application layer, which is not 5G QoS-flow or slice separation. A slicing design
(eMBB/URLLC/mIoT on separate UPF interfaces) exists as a plan only (experiment "E6", not run).
No result in either paper may be described as slicing.
