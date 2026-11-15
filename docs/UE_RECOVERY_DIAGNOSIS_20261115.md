# Why robots stayed lost: UE recovery and channel calibration (15 Nov 2026)

The campaign was paused at 23:36 on 14 Nov because all-4 duty-ready was 0–4 %
in every condition and robots stayed disconnected for the rest of a run.
These tests ran on stack s1 (sar_g3_rural, cudu, midhaul radio, PX4, flat
fading), on robot delta, with the channel bridge stopped. Raw outputs are in
`logs/stacks/s1/ue_*_delta.txt`.

## Test validity

- `ue_resilience_delta.txt` and `ue_recovery_delta.txt` (overnight) are **invalid**.
  - The TUNs were not in the robot namespaces, so the C2 ping to the UE IP
    was answered by loopback whenever the TUN existed.
  - `NETNS_MODE` only checks that `/run/netns/*` exists, and stale files pass.
- Both tests now call `ensure_netns()` and abort if any TUN is outside its namespace.
- Every result below was measured through the robot namespaces.

Path loss in this report is the telnet `ploss` value. The UE reports SINR of about 40 minus ploss.

## 1. Holding the link (attached UE, 45 s per level)

`ue_resilience2_delta.txt` and `ue_resilience3_delta.txt`:

| Fading | 10 | 15 | 20 | 25 | 28 | 31 dB |
|---|---|---|---|---|---|---|
| Rician K 7 dB, slow (forgetf 0.9999) | 0 % | 0 % | 0 % | 0 % | 0 % | 100 % |
| Rayleigh, slow (forgetf 0.9999) | 0.7 % | 91 % | 100 % | | | |
| Rayleigh, Doppler 16 Hz (forgetf 0.9946, 1.5 m/s) | 0 % | 0.4 % | 0.4 % | 81 % | | |
| Rician K 0 dB, Doppler 16 Hz | 0 % | 0 % | 0.8 % | 87 % | | |
| Rician K 3 dB, Doppler 16 Hz | 0 % | 0 % | 0 % | 98.5 % | | |

Values are C2 ping loss.

- At the Doppler a moving robot has, losing line of sight costs about 5–8 dB, which is plausible.
- With slow fading, as for a static robot, a deep fade can last seconds and drop sync. Section 2 explains why the UE then does not come back.

## 2. Re-acquiring the cell after losing sync (no restart)

`ue_recovery2_delta.txt`: the UE was knocked out at 60 dB Rayleigh, then the
test level was restored and C2 watched for 120 s.

| Restored at | 25 | 20 | 15 | 10 | 5 dB |
|---|---|---|---|---|---|
| No fading | no | no | no | back in 1 s | back in 1 s |
| Rician K 7 dB | no | no | no | no | back in 1 s |

- In the overnight run (before netns), delta stayed in a "synch Failed / re-sync" loop for hours at 15 dB with K 7 dB.
- A freshly relaunched UE failed to attach at 20 dB under both fadings, but attaches at 10 dB.

Re-acquisition therefore needs about 20–25 dB more signal than holding the link: a reported SINR of roughly 30–35 dB.
A 3GPP UE detects the SSB at around −6 dB SNR `[VERIFY: e.g. TS 38.133 SSB detection requirements]`.
This gap is a property of the emulator.
It is why the watchdog's relaunches failed (about 40 % of re-attaches) and why lost robots never returned.

## 3. Path-loss calibration (the main cause of low readiness)

`channel_bridge.py` maps the 3GPP path loss PL to the emulator as
`ploss = baseline_r + (PL − pl_ref)`, where:

- `pl_ref` is the loss at 50 m horizontal (about 80 dB);
- `baseline_r` is 3–15 dB per robot, kept from the old 4-robot testbed, where the robots were made different on purpose;
- the result is clamped to 0–45 dB.

Recent links in `logs/stacks/s1/g3_channel_log.csv`:

| | Median PL | Emulator ploss | Outcome |
|---|---|---|---|
| LoS | 84–89 dB | low | link holds |
| NLoS | 109–115 dB, tail to 165 dB | 20 dB or more over pl_ref, plus the baseline | at or past the cliff |

In the two fix-test runs, robots spent much of the time at or past the cliff (`channel_bridge_log.csv`, last 1200 rows):

| Robot | Share of time with applied DL loss ≥ 28 dB | Share ≥ 35 dB |
|---|---|---|
| alpha | 48 % | 34 % |
| bravo | 33 % | 32 % |
| charlie | 33 % | 24 % |
| delta | 58 % | 44 % |

The low values in that log include the assist's own 5 dB.

A rough link budget for a UAV small cell, with all parameters `[VERIFY]`:

- 30 dBm transmit power, 0 dBi antennas;
- 106 PRB at 30 kHz (38.2 MHz), UE noise figure 7 dB, so N ≈ −91 dBm.

This gives SNR ≈ 121 − PL dB. An NLoS link at 112 dB would have about 9 dB SNR, a working NR link, but the emulator puts it past the cliff.

On top of the mapping, OAI's decoder loses the link at about 12 dB SINR (K 7 dB), where real NR with MCS 0 and HARQ still works near −5 dB `[VERIFY]`.
Combined, the emulator is about 20 dB more pessimistic than the budget.

With each robot at or past the cliff a third to over half of the time, the chance that all four are up at once is small.
All policies then sit at 0–10 % all-4 ready, and the experiment cannot tell them apart.

## 4. What was changed (in our code only; no OAI, Open5GS or Gazebo config)

- `scripts/sync_assist.py`, hooked into `channel_bridge.py`, on by default (`SAR_SYNC_ASSIST=0` turns it off).
  - Trigger: the UE log shows searching, and the mean modelled DL loss is ≤ 28 dB (the measured hold limit).
  - Action: both links get 5 dB with no fading until re-sync plus 5 s.
  - Logging: events go to `logs/sync_assist_log.csv`; state goes to `/tmp/sync_state.json`.
- `mission_runner.py` watchdog: it no longer relaunches a UE that is alive and searching.
  - It still relaunches a dead UE, or one that has searched 600 s while eligible for the assist.
- `auto_patrol.reattach_ue`: it now relaunches with the run's fading model and redraw period. Before, it used the default channel.
- `worker.sh`: it now pins itself to the non-radio CPUs. Before, relaunched UEs were left unpinned.

Two 5-minute fix tests with hover and seed 1 (`fixtest` queue; never pooled):

| | All-4 ready | ≥3/4 ready | Longest outage |
|---|---|---|---|
| damaged30, pre-fix | 5.7 % | 22.5 % | 250 s |
| damaged30, with assist | 10.0 % | 23.9 % | 209 s |
| forest, pre-fix | 0.0 % | 5.0 % | 251 s |
| forest, with assist | 2.9 % | 5.0 % | 270 s |

The assist works: UEs re-sync about 6 s after it starts.
But NLoS links whose modelled mean is near the cliff drop again within 1–3 s, because of the calibration in section 3.
The assist cannot fix the calibration, and should not try to.

## 5. Proposed recalibration (needs the user's decision)

Map the 3GPP path loss through a link budget, so that OAI's decoding cliff falls where a real NR link's cliff would be:

- Hold-limit anchor: K 7 dB holds at 28 dB ploss, so treat 28 dB as the real cliff, taken as SNR ≈ −3 dB `[VERIFY]`.
- With SNR = 121 − PL, the real cliff is at PL ≈ 124 dB. So **ploss = PL − 96 dB** on the downlink.
- Uplink: about 5 dB weaker, from UE 23 dBm vs gNB 30 dBm and the noise-figure difference `[VERIFY]`. This matches the current DL/UL offset.
- **Drop the arbitrary per-robot baselines** in the 3GPP worlds, so robots differ only by geometry.

Expected effect:

| Link | PL | ploss | Outcome |
|---|---|---|---|
| LoS | ~87 dB | ~0 | holds |
| Typical NLoS | 110–115 dB | 14–19 | holds, with fading losses |
| NLoS tail | 125–165 dB | 29+ | real coverage holes |

That is a range where UAV placement can matter.
All runs after the change would be a new pre-registered set. The 16 pre-fix runs stay labelled pre-fix and are never pooled.

## 6. Decision and implementation (15 Nov, user agreed)

- **Recalibration**, in `channel_bridge.py` for `sar_g3_*` worlds:
  - DL ploss = PL − `SAR_PL_CAL_DB` (96); UL adds `SAR_UL_OFFSET_DB` (5);
  - no per-robot baselines; clamp 0–45 dB.
- **Sync assist** is kept as a disclosed emulator compensation, equal for all arms.
- **Run-set version v2:**
  - every new run ID carries `_v2_` (`make_queue.py`);
  - `analyse.py` (`ANALYSE_VERSION`) and `scripts/ai/train.py` read v2 runs only.
- **Pre-fix runs** (8 baseline, 8 explore, smoke) keep their files.
  - Their queues are archived in `~/sar_queue/_prefix_*`.
  - They are never pooled with v2.

Preview: logged 3GPP path loss from earlier runs replayed through the new mapping (`g3_channel_log.csv`, both stacks):

| Scenario (rubble) | Share ≥ 22 dB (NLoS cliff, Doppler) | Share ≥ 28 dB |
|---|---|---|
| RMa (rural, hilly, forest) | 0 % | 0 % |
| UMa, rubble 0 | 7–8 % | 4 % |
| UMa, rubble 10 | 34–39 % | 24–26 % |
| UMa, rubble 20 | 29–41 % | 28–41 % |
| UMa, rubble 30 | 33–39 % | 32–38 % |
| UMi (street level) | 82–96 % | 80–93 % |

Under this budget, the open terrains are not coverage-limited. Placement can only matter in urban and damaged conditions.
The v2 smoke (8 conditions, hover, 300 s) checks this with real readiness.
