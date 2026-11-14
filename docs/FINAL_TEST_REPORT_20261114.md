# Final test, 14 Nov 2026: checks of upgrades 1–5

Run by `run_final_test.sh` (05:22–11:19 SAST). Two sites in sequence, open field then
Platteklip. Each site had six 30-minute hover runs: single gNB (mono), and the CU/DU split
at 0, 2, 5, 10 and 20 ms one-way F1 delay. Every run used the same seed, 1794000001, and
the full realistic stack: CU/DU split, flat Rayleigh/Rician fading, PX4 x500 in 5 m/s wind,
adaptive MOBDrone video, robot sensors, and Sionna RT plus terrain-following units on
Platteklip.

Numbers come from `scripts/final_test_check.py` (output: `logs/final_test_check.csv`).
Each site has one seed, so differences between runs are **not established**. This is a
health check of the upgrades, not a result.

## Two runs are void

| run | what happened | evidence |
|---|---|---|
| open field, cudu 20 ms | UE alpha aborted (core dumped) at start-up; bring-up failed; no data | `logs/campaign_20261114_073052/sar_open_field_stackup.log`; no core dump left, and this is the only such abort in all November campaigns |
| open field, cudu 5 ms | the channel bridge never wrote a row: ploss was 0 on 100 % of rows and no fading-log rows exist in the window, so the run had **no path loss and no fading** | `channel_bridge_log.csv` and `channel_fading_log.csv` both have a gap from 07:30:52 to 08:07:59; its "100 % all-4-up" is an artefact |

The sweep's automatic checks passed the 5 ms run as OK. Both runs need a rerun. The bridge's
console log was overwritten, so it is unknown whether it exited (telnet verification
`FATAL`) or waited forever for the UAV pose.

Fixes made after the test (not yet committed):

- `start_full_stack.sh`: bring-up now fails unless the bridge is seen applying path loss
  within 120 s, or if the bridge exits. Before, it only printed a NOTE.
- `run_research_campaign.sh`: retries a failed bring-up once and keeps the failed attempt's
  logs (`failed_bringup_N/`). Each run now keeps its bridge console log
  (`<world>_ch_bridge.log`).
- `run_f1_sweep.sh`: new check `PLOSS_ZERO` (more than 50 % of ploss samples are 0). Tested:
  it flags the void run and passes a good one.
- `channel_bridge.py`: a patrol teleport (~85 m in one tick) was read as 1300–2000 Hz
  Doppler and scrambled that link's fading state for one tick, 10 times in 6 h (10 of
  33,553 ticks). Speeds above 30 m/s are now treated as teleports (speed 0).

## Per-upgrade checks (the 10 valid runs)

**U1 CU/DU split.**
- Every run's setup file shows the intended layout, the radio thread pinned to CPU 2, and
  the intended F1 delay.
- The F1 delay shows up in the C2 round trip. Median C2 RTT on Platteklip: 34.2, 42.0,
  53.9, 62.1 and 83.5 ms at 0, 2, 5, 10 and 20 ms. That is +7.8, +19.7, +27.9 and +49.3 ms
  against the +4, +10, +20 and +40 ms a pure 2×delay would add.
- On open field: 33.4, 37.9 and 52.0 ms at 0, 2 and 10 ms.
- Mono and cudu 0 ms are close: 32.0 vs 33.4 ms (open field) and 38.9 vs 34.2 ms
  (Platteklip).

**U2 adaptive video.**
- Frame delivery was 99.8–100 % in every valid run, and no video sample was missing.
- Mean goodput per robot: 2.9–3.4 Mb/s on open field, 6.5–7.4 Mb/s on Platteklip.
- The open-field robots range further (1.4–1.6 km of patrol path vs 0.24–0.67 km) and see
  more path loss (mean ploss 13.4–14.5 vs 6.3–7.3 dB), so the rate controller picks lower
  rungs.
- Median video latency rises with F1 delay: 41 → 69 ms on Platteklip.

**U3 fading.**
- About 3,200–3,560 fading-log rows per valid run, all in mode `flat`.
- Rician factor `riceanf` on open field is 0.045–0.151: the LoS-probability-scaled K is at
  most 13.3 dB [VERIFY].
- On Platteklip, 99.5 % of samples are at K 13.3 dB, and 0.5 % are Rayleigh (`riceanf` 1.0),
  where Sionna finds no LoS.
- Doppler follows motion: median 11.4 Hz on open field (about 1 m/s at 3.5 GHz) and 2.7 Hz
  on Platteklip (the slower walking pace on slopes).

**U4 PX4.**
- The drone was in OFFBOARD mode 99.9 % of the time and held 40.0 m AGL (Platteklip 364.8 m
  absolute), with an altitude SD of 0.01–0.05 m and a horizontal wander p95 of 0.14–0.15 m.
- The battery ended at 74–75 % after 30 min, which matches the 120-min endurance
  assumption. No swap was due (the threshold is 25 %).
- In 5 m/s wind (drag scale 0.15 [VERIFY]), this hold is tighter than a real x500 would
  manage. That is worth a sentence in the paper's limitations.

**U5 real terrain.**
- On Platteklip, Sionna RT was serving, and ploss reached 31.7–44.9 dB.
- The kinematic units kept close to 20 Hz (19.3–19.9 ticks/s in the last run) and walked
  0.24–0.67 km per run (Tobler-slowed), against 1.4–1.6 km for the wheeled robots on open
  field.

**Sensors.**
- Delivery was 94.3–100 % for telemetry, LiDAR and thermal, with median latency 32–61 ms.
- Latency rises with F1 delay, as expected.

## Outcome per run (single seed: indicative only)

C2 is counted as up when loss is below 50 %. The metric is time-weighted, as in
`scripts/ml/final_repeats_interim.py`.

| site | layout | F1 ms | C2 up % | all-4-up % |
|---|---|---|---|---|
| open field | cudu | 0 | 92.0 | 70.3 |
| open field | cudu | 2 | 91.7 | 72.1 |
| open field | cudu | 10 | 89.6 | 65.9 |
| open field | mono | – | 90.9 | 70.9 |
| open field | cudu | 5 | void | void |
| open field | cudu | 20 | no data | no data |
| Platteklip | cudu | 0 | 94.0 | 76.1 |
| Platteklip | cudu | 2 | 96.5 | 85.9 |
| Platteklip | cudu | 5 | 99.3 | 97.2 |
| Platteklip | cudu | 10 | 99.0 | 95.9 |
| Platteklip | cudu | 20 | 99.4 | 97.8 |
| Platteklip | mono | – | 99.7 | 98.6 |

There is no monotonic F1-delay effect at one seed. Platteklip cudu 0 ms (the first run after
switching sites) is the lowest, with 8 self-recovered watchdog events. More seeds are needed
before any claim about split vs mono.
