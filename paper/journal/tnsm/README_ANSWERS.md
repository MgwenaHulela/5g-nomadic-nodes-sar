# Answers: final technical questions (Q1–Q16) and energy questions (E1–E10)

Journal campaign **j1** (460 valid missions, 23–30 Nov 2026), IEEE TNSM manuscript.
Checked against the code and logs on 30 Nov 2026. Paths are relative to the repository root.
**Implemented** = in the code and used in j1. **Not implemented** = absent. ⚠ = needs action or
confirmation.

---

## Part 1 — Technical questions

### Q1. What exactly does LightGBM predict?
**Future service readiness**, a binary target:
P( robot *i* is duty-ready at *t* + 20 s | UAV at candidate position, robot's measurements at *t* ).
It does not predict link failure, throughput or signal strength.
- Label: the robot's logged `duty_ready` flag 20 s later (±2 s); the candidate position used in
  training is where the UAV actually was 20 s later. (`scripts/ai/train.py: samples()`,
  `HORIZON_S = 20` in `scripts/ai/features.py`)
- Duty-readiness itself combines C2, telemetry, LiDAR, thermal and video (Q9/Q10), so the model
  predicts a **service** outcome, not a radio one.

### Q2. What are all the input features?
19 features per (robot, candidate) pair (`scripts/ai/features.py: robot_features()`;
list in `scripts/ai/model_report.json`):

| Group | Feature | Unit | Source |
|---|---|---|---|
| Geometry, current | `d2_cur`, `d3_cur`, `elev_cur` | m, m, ° | GPS of UAV and robot |
| Geometry, candidate | `d2_cand`, `d3_cand`, `elev_cand` | m, m, ° | GPS + candidate |
| Geometry | `cand_h_above_robot` | m | candidate height − robot height |
| Radio (DU MAC) | `ul_snr_db`, `ul_bler`, `ul_mcs`, `cqi`, `ph_db`, `ul_retx` | dB, ratio, index, index, dB, ratio | gNB MAC statistics |
| Service | `c2_deliv`, `c2_p95`, `c2_dl_p95` | %, ms, ms | C2 probe |
| Service | `aoi_ms` | ms | telemetry age of information |
| Service | `vid_mbps` | Mb/s | video receiver |
| Service | `ready_now` | 0/1 | readiness now |

Missing values: −1 (C2 delays 2000 ms, AoI 60 000 ms, ready_now 0).
**Never used** (asserted in code via `FORBIDDEN`): path loss, computed RSRP, LoS, terrain,
world name, building, O2I, diffraction, vegetation, canopy, shadowing. Three "move" features
(`move_m`, `delev`, `d3_ratio_db`) are computed but dropped (`DROP_FEATURES` in `train.py`)
because they encoded the exploration schedule. Ground elevation is used only to set height
targets above ground, not as a model input.

### Q3. How was the offline training dataset generated?
- 40 **exploration missions** (policy `explore`, v3 setup, run IDs containing `_v3_`, not in
  `scripts/mission/excluded_runs.txt`), 20 min each: damaged urban 17, hilly 7, forest 6,
  urban 6, rural 4.
- The exploration UAV flew to random positions around the team (random offset and height
  25–100 m AGL) on a fixed schedule, with the same midhaul guard, so that many
  (position, outcome) pairs were observed.
- Every logged second after the 20 s warm-up, for each of the 4 robots, gives one sample when
  the UAV position 20 s later is known: **185 600 samples, 66.3 % positive**.
- Model: LightGBM 4.7.0, binary, 300 trees, learning rate 0.05, 31 leaves, ≥ 50 samples per
  leaf, feature fraction 0.8, **no row bagging** (`bagging_freq = 0`), no class weighting,
  no regularisation, no tuning (`scripts/ai/model.txt`, frozen).

### Q4. How are training, validation and testing separated?
- **No random train/test split** (seconds of one mission are autocorrelated).
- **Model validation:** leave-one-terrain-out — train on four terrains, test on the fifth
  (`train.py`, report `lot`; extended metrics in `model_eval_v3_19feat_20261116.json`).
- **Closed-loop test:** the j1 campaign used **fresh seeds (1794300001–10)** never used for
  training or tuning; exploration used different seeds and a different policy.
- **AI-LOWO:** separate models trained without any sample of the test world
  (`scripts/ai/train_lowo.py`); the damaged conditions use the model trained without any urban
  data. Mapping in `scripts/mission/make_queue.py: LOWO_WORLD`.
- **Leakage prevention:** terrain-blind features (Q2), world-level hold-out, fresh seeds,
  frozen model (SHA-256 in `~/sar_queue/journal/FREEZE.json`).
- ⚠ Same simulator for training and test: generalisation to real hardware is not shown.

### Q5. How does online adaptation work, and which parameters are updated?
**The LightGBM model is never updated during a mission.** AI-Full adds a Gaussian process (GP)
correction on top of it (`scripts/ai/ai_policy.py: _gp()`):
- Input: candidate offset from the team centroid (dx, dy) and height AGL.
- Target (residual): *y_k* = (observed fraction of robots ready from 5 s after decision *k*
  until the next decision) − (model's mean predicted readiness at the chosen position).
- Kernel `0.1·RBF(length_scale = [60, 60, 25] m) + White(0.02)`, **fixed hyperparameters**
  (`optimizer=None`). Only the GP's data set grows; nothing is re-optimised.
- Fewer than 3 residuals: mean 0, std 0.3.
- Score bonus: GP mean + 0.15 × GP std (upper confidence bound).
- **AI-Offline** = identical controller with the GP switched off.

### Q6. How are candidate positions generated, evaluated and selected?
(`ai_policy.py: choose()`)
1. **Generate:** team GPS centroid + offsets −90…+90 m in 30 m steps (7 × 7 = 49) × heights
   {30, 45, 60, 80} m above local ground (196), + the current position = **197 candidates**.
2. **Evaluate:** for each candidate and each robot, model probability *p_i*.
   J(u) = mean_i p_i + 0.5·min_i p_i + μ_GP(u) + 0.15·σ_GP(u) − 0.03·‖u − u_t‖/100 m.
3. **Constrain (midhaul):** infeasible if measured midhaul SNR − (FSPL(candidate) − FSPL(now))
   at 5.8 GHz < 18 dB, or within 40 m of a position where the midhaul *measured* < 18 dB.
   Staying is always feasible.
4. **Select:** argmax J over feasible candidates; move only if it beats staying by ≥ 0.03.
5. **Override (every call):** if the measured midhaul SNR < 18 dB, fly back to the last
   position that measured ≥ 22 dB.

### Q7. How frequently does the controller decide?
- New placement decision every **15 s** (`DECIDE_S`); the midhaul guard is checked on every
  runner call (about once per second).
- About **76 decisions per 20-min mission**.
- Decision time (95th percentile per mission, median over missions): **42.5 ms** AI-Offline,
  **53.3 ms** AI-Full, 48.3 ms AI-LOWO — well under the 15 s period.
- Host (checked 30 Nov): Intel Core Ultra 7 270K Plus (24 cores, up to 6.9 GHz), 32 GB DDR5
  (2 × 16 GB, 4800 MT/s), NVIDIA GeForce RTX 5060 Ti 16 GB (driver 580.178), Gigabyte B860M DS3H
  WIFI6E, Ubuntu 22.04.5 LTS, kernel 6.8; LightGBM 4.7.0, scikit-learn 1.7.2, NumPy 1.26.4.
  Two isolated stacks ran in parallel, each with its radio thread pinned to a dedicated core;
  the controller shares the host with the full emulation, so the timings are conservative.

### Q8. What does the Oracle know that the AI does not?
(`scripts/mission/oracle_policy.py`)

| Information | AI | Oracle |
|---|---|---|
| World geometry (terrain, buildings, trees) | no | **yes** |
| Platform channel model (path loss, LoS, diffraction, O2I, vegetation) | no | **yes** (deterministic part) |
| Midhaul model and ground-station position | measured SNR only | **modelled SNR at any position** |
| Shadowing realisation, small-scale fading | no | no |
| Protocol-stack state (queues, HARQ, UE sync) | via measured KPIs | **no** |
| Measured KPIs | yes | no |

Objective: maximise the number of robots whose modelled uplink loss is in the range where the
emulated UE holds the link; tie-break by the worst robot, then distance; reject candidates with
modelled midhaul SNR < 18 dB; re-plan every 10 s; candidates over each robot, the centroid and a
30 m grid at 40/70/100 m AGL. **It is not an upper bound**: AI-Full beats it at damaged 0 dB
(−9.8 pp, CI [−18.6, −2.3]). Call it a map-aware reference.

### Q9. Mathematical definitions of duty and critical readiness
Per robot *i*, per second *t* (after the 20 s warm-up), with indicator 𝟙[·]
(`scripts/mission/mission_runner.py`, lines ~105–114 and 672–683):

r_i(t) = 𝟙[ D_C2 ≥ 99.9 % ∧ P95_C2 ≤ 50 ms ∧ AoI ≤ 1 s ∧ D_LiDAR ≥ 95 % ∧ D_thermal ≥ 95 %
∧ G_video ≥ 0.48 Mb/s ∧ F_video ≥ 95 % ]  (duty-ready)

c_i(t) = 𝟙[ D_C2 ≥ 99.9 % ∧ P95_C2 ≤ 50 ms ∧ AoI ≤ 1 s ]  (critical-ready)

Team (all-robot) readiness: R_all = (1/T) Σ_t Π_{i=1..4} r_i(t); critical C_all likewise with c_i.
Also reported: R_≥3 (≥ 3 robots ready), worst robot = min_i (1/T) Σ_t r_i(t), longest outage =
longest run of seconds with r_i(t) = 0.
⚠ Critical readiness was added for the journal; its definition still needs author confirmation.

### Q10. Thresholds for C2, video and telemetry
| Service | Threshold | Rationale |
|---|---|---|
| C2 (downlink command) | delivery ≥ 99.9 % over a rolling 10 s window; p95 one-way delay ≤ 50 ms | Nearest standard: 3GPP TS 22.125 / TR 36.777 UAV C2. The 10 s window is needed to resolve 99.9 % at 100 Hz. |
| Telemetry | age of information ≤ 1 s (10 Hz stream) | Design choice: position/state no older than 1 s. |
| LiDAR, thermal | delivery ≥ 95 % each (10 Hz) | Design choice. |
| Video (uplink) | goodput ≥ 0.48 Mb/s and ≥ 95 % of frames | 0.48 Mb/s = lowest rung of the encoding ladder; design choice. |

No standard defines SAR-robot service levels; everything except C2 is a design choice.

### Q11. How is F1 midhaul degradation implemented?
(`scripts/midhaul.py`, `scripts/midhaul_shaper.py`)
- Modelled 5.8 GHz point-to-point link, 40 MHz channel, 20 dBm per side, 3 dBi UAV antenna,
  14 dBi tracking panel on a 3 m mast, 7 dB noise figure.
- Loss = free space + world excess loss on the ray (ITU-R P.526 terrain diffraction,
  P.833 vegetation, 20 dB per building crossed).
- SNR → highest IEEE 802.11ac MCS meeting its threshold → capacity = 0.65 × PHY rate.
- Packet loss: 0 above MCS0 + 2 dB, rising linearly to 100 % at MCS0 − 2 dB.
- Delay: radio latency + propagation.
- Applied every channel update as a **Linux `netem` queue** on the F1 (CU↔DU) and MAVLink
  traffic; at 100 % loss all F1 traffic is dropped.
  ⚠ Whether the F1 SCTP association then times out and the DU drops is unresolved: the
  conference text says it does, but a 14 Nov test found F1 survived a 7-min cut. Do not state
  either until checked in the logs (the j1 summaries record midhaul-down seconds and F1 packets
  dropped, which are safe to report).
- Parameters are modelling assumptions, not measurements.

### Q12. How are the damaged environments generated?
(`worlds/g3/make_world.py`, `scripts/g3_channel.py`)
- The urban world (600 × 600 m, 80 buildings) contains **five collapsed buildings**
  (two collapsed houses, a fire station, a police station, an industrial building).
- In the damaged mission the robots walk to collapsed buildings, **enter them** to a casualty,
  triage for 180 s, and move on.
- Indoor loss: 3GPP TR 38.901 outdoor-to-indoor loss with the indoor distance measured along
  the ray, using the **low-loss wall model** for collapsed buildings, plus a **rubble loss
  L_rub ∈ {0, 10, 20, 30} dB** (`SAR_RUBBLE_DB`).
- Same world, routes and seeds at every rubble level: only L_rub changes.

### Q13. How are confidence intervals and comparisons computed?
(`scripts/mission/journal_analyse.py`)
- Unit: per-seed paired difference between two controllers in one condition.
- **Percentile bootstrap** of the mean difference: 10 000 resamples over the seed-level
  differences, `numpy.random.default_rng(20261123)`, same seed for every contrast.
- **Established** = interval excludes 0 and ≥ 5 pairs.
- Primary contrast (fixed before the campaign): AI-Full − B2 in R_all, per condition.
  Everything else is secondary/exploratory.
- **No multiple-comparison correction** in the current analysis.
  ⚠ Add Holm-corrected paired permutation p-values for the primary family, and effect sizes
  (e.g., paired Cohen's d or the mean difference with CI, already available).

### Q14. Same seeds and trajectories across controllers?
**Yes for robot paths and shadowing; no for small-scale fading.**
- Robot paths, routes, building order and casualty positions derive from the seed
  (`mission_runner.py`: `random.Random(seed)`), identical for every controller.
- Log-normal shadowing is seeded from the same seed (`g3_channel.py: Shadowing(seed)`).
- **Not paired:** small-scale fading (drawn inside the OAI RF simulator), protocol timing, and
  of course the UAV's own trajectory (that is the treatment).
- Each mission starts from a fresh bring-up of the full stack.

### Q15. Which experiments or datasets overlap with NOMS?
- **No data overlap.** NOMS uses the v3 campaign (seeds 1794100001–5, hover vs centroid,
  60 missions, 15–17 Nov). The journal uses j1 (seeds 1794300001–10, 460 missions, 23–30 Nov).
- **Shared infrastructure, not results:** the platform, channel and midhaul models, traffic,
  duty-readiness definition, worlds, and the B1 rule. Described independently in both.
- **Indirect link:** the AI model was trained on v3 *exploration* missions, which NOMS does not
  report.
- **New in the journal only:** learned controllers, B2, oracle, AI-LOWO, rubble 10/20 dB,
  antenna sweep, conventional-KPI and compute analyses.
- ⚠ v3 code was not committed, so byte-level identity of the platform between the two cannot be
  shown; the datasets are never pooled. Disclose the NOMS submission in the cover letter.

### Q16. Is genuine 5G network slicing implemented?
**No.** One PDU session per UE on the default slice; no S-NSSAI separation, no per-slice
scheduling, no 5G QoS-flow differentiation. The only differentiation is **application-level**:
the robot-side video shaper lets C2, telemetry and sensor traffic bypass it with strict
priority. A slicing design exists as a plan only (not run). Do not claim slicing or QoS flows.

---

## Part 2 — Energy questions

### E1. Does the controller already penalise UAV movement?
**Yes.** −0.03 per 100 m of 3-D distance from the current position (`MOVE_COST_PER_100M`), plus
a 0.03 hysteresis before moving. This is a score penalty, **not** a physical energy model.

### E2. Does it penalise unnecessary altitude changes?
**Only implicitly.** The movement cost uses 3-D distance, so climbing counts like horizontal
motion. There is **no separate climb/descent or altitude-holding penalty**, although climbing
costs more energy than horizontal flight on a real multirotor.

### E3. Are timestamped position, velocity, acceleration and altitude trajectories retained?
- **Yes at 1 Hz** for every j1 mission (`px4_telemetry_<run>.csv`, 460 files) and the v3
  missions: timestamp, x/y/z, vx/vy/vz, speed, battery %, flight mode, armed/in-air, target,
  distance to target, swap state.
- Also in `mission_<run>.csv` (1 Hz): UAV x/y/z and height above ground.
- **Acceleration is not logged**; it can be derived by differencing velocity (1 Hz, so coarse).

### E4. Does the PX4 simulation model battery discharge?
**Yes, but not physically.** PX4 SITL's simulated battery drains **linearly with time while
armed** (`SIM_BAT_DRAIN = 120 min` endurance, `scripts/uav_px4.py: px4_params()`), independent
of speed, climb or payload. Battery swaps are modelled (fly home, land, wait, resume) but did not
occur in 20-min missions (battery stays above ~85 %). **The logged battery % therefore says
nothing about the energy cost of a controller.**

### E5. UAV mass, payload and battery specifications
- Airframe: PX4 **x500** model, base mass **2.0 kg** (PX4 Gazebo model `x500_base`), PX4 v1.17.0.
- **No DU/radio payload mass** is added to the model.
- **No battery capacity/voltage** is modelled; only the 120-min endurance parameter (chosen for
  a larger/hybrid SAR drone; a stock x500 battery cannot do this).
- ⚠ Wind: the conference text says 5 m/s, but **no wind setting was found in this repository**;
  verify (PX4/Gazebo world) before stating it.

### E6. Can propulsion energy be estimated separately from communication and computation?
- **Propulsion: yes, retrospectively.** The 1 Hz position and velocity logs allow a standard
  rotary-wing power model (hover, induced, profile and parasitic power as functions of speed,
  plus climb power) to be integrated per mission for all 460 missions without new runs.
  ⚠ The model's parameters (mass incl. payload, rotor area, drag) must be chosen and justified,
  and the reference for the model verified before citing.
- **Communication and computation:** not measured or logged. Could only be added as assumed
  constants (e.g., DU/SDR and compute board power from datasheets) — constant per mission, so
  they would not differ between controllers except through mission length (identical here).

### E7. Can the controller receive remaining battery capacity as an input?
**Not currently.** The PX4 client exposes `battery()` (`scripts/uav_px4_client.py`), but the
policy does not read it, and the model was not trained with it. Technically easy to add, but
with the current linear battery model it would carry no information about controller behaviour.

### E8. Can the controller hover when the expected benefit is negligible?
**Yes, already implemented.** "Stay" is always a feasible candidate, and the UAV moves only if
the best score exceeds staying by ≥ 0.03 (hysteresis). AI-Offline moves in 18.7 % of decisions,
AI-Full in 36.3 % (the GP's exploration bonus adds moves).

### E9. Can we introduce a mission-endurance constraint?
**Not implemented.** Feasible: e.g., require predicted remaining energy ≥ energy to return home
+ reserve, using a physical energy model (E6). Battery swaps already exist as a mechanism.

### E10. Can we evaluate multiple energy penalty weights (readiness–energy Pareto front)?
**Not done yet; feasible.**
- The existing penalty λ (0.03 per 100 m) is a single point. A Pareto front needs new runs with
  several λ values (or a physical energy term in J) — the existing logs cannot replay a
  different controller.
- **Minimum additional campaign (proposal):** AI-Offline with an energy term at 2–3 weights, in
  forest, hilly and urban (where placement matters), 10 paired seeds (same seeds as j1) → 60–90
  missions (~12–18 h on two stacks). The existing j1 runs of B1, B2, AI-Offline and AI-Full
  serve as the other points of the front, with energy computed retrospectively (E6).
- ⚠ Run only after a hardware check of the lab PC (7 hard crashes during j1) and with the
  energy model frozen in advance, like j1.

### Answer to "extend the movement penalty instead of a separate controller?"
Yes: the cleanest design replaces the abstract term −λ·distance in J with −λ_E·E_prop(u_t → u)
(propulsion energy of the move plus hover energy for the dwell), using the same model,
candidates, guard and hysteresis. Then **"AI-Energy" = AI-Offline + a physical energy term**, and
λ_E = 0 recovers AI-Offline without the movement penalty. Nothing in the current code does this
yet.

---

## Summary of open items (⚠)
1. Confirm the critical-readiness definition.
2. Record host CPU/cores/RAM for the compute claim.
3. Holm-corrected primary-family p-values and effect sizes.
4. Verify the wind setting before stating it.
5. Choose and justify a rotary-wing energy model and its parameters (incl. DU payload).
6. Decide whether to run the energy campaign (60–90 missions) after a hardware check.
7. Disclose the NOMS submission in the cover letter; never pool v3 and j1.
