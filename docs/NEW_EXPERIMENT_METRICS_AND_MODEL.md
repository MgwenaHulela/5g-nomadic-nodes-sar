# New experiments: metrics and model design (decided 14 Nov 2026)

Paper: *AI-assisted UAV-mounted 5G base stations for multi-robot search-and-rescue
communications*. Five terrains, governed by 3GPP TR 38.901 and ITU-R P.526 and P.833 (rows
1–5, `worlds/g3/`).

Stack in every run:
- **Radio:** OAI CU/DU split, with the DU on the UAV and the CU and core in a portable ground
  kit. F1 crosses a UAV-to-kit radio midhaul.
- **Flight:** PX4 in wind.
- **Robots:** 4 robots with C2, telemetry, LiDAR, thermal and video traffic.

Nothing here is a result. The decisions in this document were made on Sat 14 Nov. The
thresholds give their source, or say that they are a design choice.

## 1. The question the model answers

> Where should the UAV be so that **every robot can do its job**: it can be commanded, it
> reports where it is and what it sees, and its data reaches the command post in time? All of
> this while the UAV keeps its own link to the ground kit (midhaul).

"Strongest radio" is not the goal. A robot with good SINR whose telemetry is stale, or whose
C2 is late, cannot do its duty. The model is therefore **trained on the robots' service
outcomes**, not only on radio measurements.

## 2. Metrics: what, why, how

Each metric has a level, a definition, the reason it matters, and its source in the stack.

### 2.1 Mission level (the primary outcome)

| Metric | Definition | Why | How |
|---|---|---|---|
| **All-robots duty-ready %** (PRIMARY) | Share of mission time during which **all 4** robots are duty-ready at once (2.2) | The user's goal: every robot connected well enough to work. One stranded robot is a failed rescue team member. | Time-weighted over each run, from the per-robot duty-ready series |
| Per-robot duty-ready % | The same for each robot | Shows *who* is left behind (e.g. the robot inside a collapsed building) | Same |
| ≥ 3-of-4 duty-ready % (sensitivity) | Share of time at least 3 robots are ready | All-4 may sit near 0 in harsh terrains; this keeps the comparison informative there |
| Worst-robot duty-ready % | Minimum over robots | Fairness: the AI must not sacrifice one robot for the others | Same |
| Longest duty outage | Longest continuous not-ready period of any robot | A 10-minute hole matters more than ten 1-minute ones | Same |
| Time to restore | Time from a robot losing duty-readiness to regaining it | Measures how fast the system (AI + network) heals | Same |

### 2.2 Per-robot duty-readiness: the label the model learns

A robot is **duty-ready** at a given second when ALL of these hold:

| Condition | Default | Strict | Loose | Source |
|---|---|---|---|---|
| C2 command delivered to the robot (one-way downlink, rolling 10 s) | ≥ 99.9 % | ≥ 99.9 % | ≥ 99 % | Nearest 3GPP analogue: UAV C2 requirements, TS 22.125 and TR 36.777 (99.9 %). A 1 s window is too short to resolve 99.9 %. |
| C2 command delay (one-way downlink) | p95 ≤ 50 ms | p99 ≤ 50 ms | p95 ≤ 100 ms | TR 36.777 one-way C2 latency (nearest analogue); the round trip is still reported |
| Telemetry age of information | ≤ 1 s | ≤ 0.5 s | ≤ 2 s | Design choice; no standard. The text says so. |
| Thermal / LiDAR delivery | ≥ 95 % | ≥ 99 % | ≥ 90 % | Design choice |
| Video | ≥ lowest usable rung (0.48 Mb/s) with ≥ 95 % of frames | same | same | Design choice |

**Revision after the first smoke tests (14 Nov, user decision).** The command reached the robot in
10–26 ms (one-way downlink p95), but the acknowledgement took 82–252 ms on the way back, queued
behind the robot's own video. A round-trip rule failed almost every robot whatever the UAV did.
C2 is now the command reaching the robot (one-way downlink delivery and p95 delay); the round
trip is still logged. In addition:
- **robot-side priority:** a delay-adaptive uplink shaper with strict priority for C2,
  telemetry, LiDAR and thermal over video (`scripts/adaptive_uplink_cap.py`, ceiling 12 Mb/s),
  like a prioritised 5G QoS flow;
- **one search region:** the sweep robots search adjacent 45° slices of one half-disc region
  (direction from the seed). A full circle kept the centroid at home, so B1 degenerated into
  hovering.

TS 22.104 is not cited: it covers factory and power automation, not SAR robots. Results are
reported at all three settings, so the conclusions can be seen not to hinge on one choice.

### 2.3 Application layer, per robot (also model inputs, see 3)

| Metric | Definition | Why | How (source) |
|---|---|---|---|
| C2 RTT (median, p95) and loss | Echo of small C2 messages at a fixed rate, over the robot's own 5G link | Command responsiveness and reliability | C2 probe in the mission runner, per robot network namespace |
| Telemetry delivery, latency, **AoI** | Robot status (position, battery, state) at 10 Hz [VERIFY] | Freshness of the command post's picture; AoI captures delay and loss in one number | `scripts/sensors` telemetry stream (timestamps) |
| LiDAR / thermal delivery, goodput, latency | Sensor streams uplink | The robots' search payloads | `scripts/sensors` collectors |
| Video goodput, frame delivery, latency, ladder rung | Adaptive MOBDrone video | Human-in-the-loop search; the heaviest uplink load | `scripts/video` collector and rate controller |

### 2.4 Radio layer, per robot (model inputs; explain the outcomes)

| Metric | Why | How |
|---|---|---|
| RSRP, SINR, CQI (DL); UL MCS, PRBs, BLER/HARQ NACK rate | The physical link behind the outcomes; early warning before the application suffers | OAI UE logs at 10 Hz (`fast_radio_sampler.py`); gNB/DU MAC statistics [to add: per-UE UL BLER and buffer from the DU] |
| Radio link failures, re-attach time | Hard outages; the UE process dies at the RLF cliff | Watchdog log |
| UL buffer / queue delay | Congestion vs coverage: the forest lesson (queues inside the UE) | UE logs, RTT inflation |

### 2.5 Cell level

| Metric | Why | How |
|---|---|---|
| Aggregate UL/DL throughput | Cell capacity used by the team | Collectors, iperf-free (real streams) |
| Fairness (Jain's index over robots' goodput) | One strong robot must not starve the others | Computed from 2.3 |
| PRB utilisation | How close the cell is to its limit | DU MAC stats [to add] |

### 2.6 CU/DU split and midhaul (the architecture-specific metrics)

| Metric | Definition | Why | How |
|---|---|---|---|
| **Midhaul up %** | Share of time the UAV-to-kit radio carries F1 (loss < 100 %) | If it fails, the whole cell fails, whatever the robots' radio says | `midhaul_log.csv` |
| Midhaul SNR, MCS, capacity, one-way delay | Headroom of the F1 transport | A placement that serves robots but starves F1 is not a solution | `midhaul_log.csv` |
| F1 health | F1-C SCTP association state and events; F1-U loss and throughput | Confirms the split is working, not just the radio link | CU/DU logs; netem counters (`f1_delay.sh status`) |
| UAV MAVLink delivery and latency | The drone's own control and telemetry to the ground station crosses the same midhaul | The UAV must stay controllable | PX4 telemetry log, MAVLink counters |
| Single gNB vs split | The same metrics with SAR_SPLIT=mono (its NG backhaul crosses the midhaul) | The architectural question: does splitting change what the AI can achieve? | Paired runs |

### 2.7 UAV and AI cost

| Metric | Why | How |
|---|---|---|
| Distance flown, repositionings, energy (battery %) and swaps | Every move costs endurance; a jittery AI is not deployable | PX4 telemetry |
| Decision time | Must fit inside the control loop | AI log |
| Time to converge after robots move | Responsiveness | AI log + duty-ready series |

### 2.8 Ground truth: logged, NEVER given to the model

3GPP path loss and its parts (LoS flag, O2I, diffraction, vegetation, shadowing), terrain and
building geometry, the oracle's choice. They are used only to **explain** results (for
example, "80 % of outages were O2I behind rubble"). The forbidden-input rule
(`ploss_dB`, `rsrp_computed_dBm`, any terrain label) is enforced in the new code too.

## 3. The model

**Terrain-blind:** it sees only what a real deployed system can observe.

**Inputs (per decision, every few seconds):**
- UAV: GPS position, altitude, velocity, battery.
- Each robot:
  - GPS position and velocity → geometry relative to the UAV (horizontal distance,
    elevation angle, bearing), the spread of the team;
  - radio KPIs (2.4);
  - application KPIs (2.3), including C2 and telemetry AoI;
  - their recent history (trends over the last ~30 s).
- Midhaul and CU/DU KPIs (2.6), and the kit's GPS position (known: the team set it up).

**What it learns (labels, from robot-side measurements):** for a candidate UAV position, the
probability that each robot is **duty-ready** over the next T seconds (2.2), plus expected C2
p95, telemetry AoI and stream delivery, and whether the midhaul stays up.

**How it decides:** it scores candidate UAV positions by expected **all-robots duty-ready**
(primary), with a fairness term for the worst robot, a hard constraint on the midhaul, and a
movement / energy cost. It flies to the best one through PX4.

**How it learns:**
1. **Offline:** trained on exploration data from all terrains. Evaluation is
   leave-one-terrain-out, so the model is always tested on a terrain it did not see.
2. **Online:** during the mission it corrects its predictions with the live measurements
   (a residual model, e.g. a Gaussian process over position). Terrain-blind models cannot know
   a terrain in advance; they must learn it on the spot (the lesson of the earlier work).
   The ablation separates the two parts: offline-only vs online-only (a Gaussian process from
   scratch) vs both.

**Training data:** exploration runs in every terrain, where the UAV deliberately visits varied
positions and altitudes while the robots do their missions, so the data contains both good and
bad placements. These use seeds that are never used for evaluation.

## 4. Experiment (decided)

Conditions (8): rural, hilly, urban, damaged buildings at rubble loss 0 / 10 / 20 / 30 dB,
forest.

| Priority | Runs | Conditions | Seeds × duration | Hours |
|---|---|---|---|---|
| Must | Arms **B0** fixed hover, **B1** robot-centroid follower, **AI** | all 8 | 5 × 20 min, paired seeds | 40 |
| Must | Exploration data (model training; seeds never used for evaluation) | all terrains | — | 10 |
| Should | **Ablation:** AI offline-only, AI online-only (Gaussian process from scratch) | hilly, urban, damaged 30 dB | 5 × 20 min | 10 |
| Optional | **Oracle** (true channel model; upper bound) | all, damaged at 0 and 30 dB only | 5 × 20 min | 10 |
| Optional | **Single gNB vs CU/DU split:** SAR_SPLIT=mono for B0 and AI (the split side reuses the main runs) | hilly, urban | 5 × 20 min | 6.7 |

The ablation addresses the earlier failure of offline-only models.

Total about 77 h of runs, about 38 h wall-clock on 2 parallel stacks, plus 25 % overhead.

Contrasts:
- **Primary contrast per terrain:** AI vs B1.
- **Secondary:** AI vs B0.

**Decision rule (fixed before any run):**
1. For each terrain, take the per-seed paired difference in all-robots duty-ready %.
2. The AI beats the baseline only if the 95 % CI, resampled over **seeds**, excludes 0.
   Otherwise the verdict is "not established".
3. Per-seed differences are always shown.
4. Per-terrain verdicts are exploratory, and no pooled claim is made.

5 seeds × 20 min replaces 3 × 30 min: with 3 seeds a paired test cannot establish anything,
and a time-block bootstrap understates the variance.

**Schedule:**

| When | Work |
|---|---|
| Sat evening to Sun 14:00 | Mission runner, DU MAC statistics, 5-terrain smoke test |
| From the smoke test | B0/B1 (model-free) on one stack, exploration on the other |
| Sun night | Train the model |
| Mon | AI arm, then the ablation |
| Any slack | Optional runs (oracle, mono) |
| **Tue 18:00** | **Hard stop for new runs** |
| Wed until 18:00 | Reruns of failed runs, and analysis only |

Fallbacks:
- If only one stack can run at a time: 3 seeds × 20 min, and drop the optional runs.
- Cut order if behind: mono, then oracle, then ablation, then seeds.

## 5. What must be built (in order)

1. **Mission runner:** robot duties per terrain; C2 probe at a fixed rate; telemetry AoI;
   one per-second log of every metric above.
2. **DU MAC statistics:** per-UE UL BLER, buffer and PRBs.
3. **Exploration policy** for training data.
4. **Model:** training and the online placement controller.
5. **Arms B0, B1, oracle,** and the campaign scripts for the matrix in 4.
6. **Analysis script** implementing the decision rule.

## 6. Status (Sun 15 Nov, 09:40): run set v2

The first campaign was paused on Sat 23:36 because all-4 ready was 0–4 % everywhere.
It restarted at 09:37 as run set v2. Cause and fix are in `docs/UE_RECOVERY_DIAGNOSIS_20261115.md`.

Why the first runs failed:

- The emulated UE did not re-acquire the cell after losing sync. It holds the link up to 28 dB emulator loss, but re-acquires only at 5–10 dB.
- The path-loss mapping was about 20 dB too pessimistic.

What changed for v2 (equal for every arm):

- **Calibration:** DL emulator loss = 3GPP PL − 96 dB, UL 5 dB weaker, no per-robot offsets. The link-budget values are `[VERIFY]`.
- **Sync assist:** a searching UE inside holdable coverage gets a clean channel until it re-syncs; every event is logged and disclosed.
- **Watchdog:** it no longer relaunches a searching UE.
- **Run IDs** carry `_v2_`. The 16 pre-fix runs are never pooled.

v2 smoke test: B0 hover, 300 s, seed 1. Pipeline check, not results.

| Condition | All-4 ready | ≥ 3 of 4 ready | Longest outage |
|---|---|---|---|
| Rural | 82 % | 98 % | 10 s |
| Hilly | 82 % | 98 % | 6 s |
| Damaged 0 dB | 72 % | 98 % | 10 s |
| Damaged 20 dB | 69 % | 97 % | 12 s |
| Urban | 53 % | 84 % | 77 s |
| Forest | 33 % | 55 % | 114 s |
| Damaged 30 dB | 28 % | 49 % | 194 s |
| Damaged 10 dB | 24 % | 85 % | 193 s |

Schedule:

| Step | Runs | Expected end |
|---|---|---|
| Baselines + exploration, 20 min each | 80 + 30 | Mon about 07:30 |
| Train the model, then AI arm + ablation | 40 + 30 | Mon about 22:00 |
| Hard stop for new runs | | Tue 18:00 |

Sensitivity analysis added 15 Nov, before any v2 baseline or AI result was read: **on-time video**.

- Definition: default thresholds plus mean video latency ≤ 1 s in that second (`analyse.py`, setting `ontime`).
- It is a latency-based approximation: the collector logs per-second mean latency, not per-frame arrival times.
- It is reported beside the main result; the decision rule stays on the default setting.
- On the 8 smoke runs it changed all-4 ready by at most 0.7 points.
