# Experiment E6: network slicing (plan, 1 Dec 2026)

Status: **plan only, nothing built.** Design agreed on 12 Nov (memory `slicing-plan`),
reviewed against the live stack on 1 Dec. Order agreed on 27 Nov: slicing first, then
NR-U with Wi-Fi.

## 1. Question

Can 5G-native separation keep the robots' critical services ready when the uplink is
congested, as well as or better than the robot-side shaper used in j1? The critical
services are C2 and telemetry. The 5G-native separation is one slice per service class
with its own data radio bearer (DRB) and logical-channel priority.

Why it matters:
- **TNSM:** the paper says "slicing is not implemented, application-level priority only"
  (Q11). E6 turns that limitation into a result.
- **Thesis:** fills the `ch9a_slicing` chapter.

## 2. What the stack can and cannot do (checked 1 Dec)

| Layer | Live build | Consequence |
|---|---|---|
| Core (Open5GS 2.8.0) | Multiple S-NSSAIs, DNNs and 5QIs per subscriber | Ready. Configuration work only. |
| OAI UE (`oai_sar`, 09c9bb998f) | `uicc0.pdu_sessions` list; one TUN per session (`oaitun_ue<N>p<id>`) | Several sessions per robot are possible. Needs a smoke test. |
| OAI CU (RRC) | Maps 5QI to a DRB. 5QI 80/82 get a **dedicated DRB**. LC priority comes from the 5QI table (`mac_rrc_dl_handler.c`). | Each slice gets its own RLC queue. The UE's logical-channel prioritisation then serves C2 before video inside every uplink grant. **This is the main mechanism.** |
| OAI DU (MAC scheduler) | Proportional fair. Each candidate carries `nssai` and 5QI "for external policies", but **no slice-aware policy** exists, and there is no E2 agent or FlexRIC in the build. | Splitting radio resources *between* robots by slice needs a C patch to the UL/DL policy (option R2 below). |
| Open5GS GBR (5QI 82) | Signalled | OAI does **not** enforce GBR in the scheduler. Never claim guaranteed rates. |

The j1 robot-side shaper (`adaptive_uplink_cap.py`, `--qos on`) keeps the backlog in the
robot's kernel. There, priority works. Without slicing, the modem holds a single queue
for all flows, and that is the problem slicing should solve.

## 3. Slice design (agreed 12 Nov; mapping still to confirm)

| Slice | S-NSSAI | DNN | Subnet / TUN (per stack) | 5QI | Robot flows |
|---|---|---|---|---|---|
| URLLC | SST 2 | `urllc` | 10.47.1.0/24, ogstun4 | 82 (fallback 80) | C2 (UDP 6001), telemetry |
| MIoT | SST 3 | `iot` | 10.47.2.0/24, ogstun5 | 7 or 9 | LiDAR, thermal |
| eMBB | SST 1 | `embb` | 10.47.0.0/24, ogstun3 | 9 | video |
| default | SST 1 | `internet` | 10.45.0.0/16, ogstun | 9 | registration, anything left |

Every robot (IMSI …780–783) gets all four sessions.

**No host configuration changes.** Each stack already runs Open5GS and Mongo in its own
namespaces (`stack_init.sh`) and reads `/etc/open5gs` read-only. The sliced stack
bind-mounts a separate config directory, `configs/open5gs_slices/`, over `/etc/open5gs`
inside the namespace. It creates ogstun3–5 there and uses its own Mongo seed. The CU,
DU and UE configs are new `_slices` copies. Live configs are never edited.

## 4. Experiment design (proposal)

**Network modes** (the factor under test):

| Mode | Description | Role |
|---|---|---|
| N0 shared, no QoS | One session; j1 platform with `--qos off` | Shows the problem |
| N1 shared + shaper | j1 configuration (`--qos on`) | Current best; the comparison baseline |
| N2 sliced | Four sessions, DRB per slice, LCP by 5QI; no shaper | 5G-native |
| N3 sliced + shaper | N2 with the shaper on the eMBB TUN only | Best of both? |
| R2 (optional) | N2 plus a slice-aware DU scheduler (PRB share or weight per SST) | Radio-level isolation between robots; needs a C patch |

**Load** (slicing only matters under congestion):
- L1 nominal: j1 adaptive video.
- L2 stress: video at a fixed 1.5 Mb/s CBR. This load caused the forest outages in
  November.

**Fixed:** placement policy AI-Full (the paper's controller), with B2 as a second
placement only if time allows. Use the j1 paired seeds 1794300001–10 and four robots.

**Worlds:**
- forest (worst uplink, most contention);
- damaged urban at 10 dB;
- hilly.

**Size:**
- Core: modes N1, N2, N3 × L1/L2 × 3 worlds × 10 seeds = **180 missions, about 65 h**
  on two stacks. This uses the j1 throughput of about 2.8 missions/h.
- Minimal: N1 and N2 × L2 × forest and damaged urban × 10 = 40 missions, about 15 h.
- Add N0: +60 missions. Add R2: +60 missions, plus about 2–3 days of C work and
  validation.

**Controls:** all modes, including N1, run on the same E6 platform build and in the same
campaign. The j1 runs are **not** reused as controls and are never pooled (same rule as
NOMS vs j1).

**Metrics:**
- **Primary:** critical readiness (C2 + telemetry) for N2 − N1 and N3 − N1, paired, per
  world and load. Specify the Holm-corrected family in advance.
- **Secondary:**
  - R_all;
  - C2 p95 one-way delay;
  - telemetry AoI;
  - video goodput and frame delivery;
  - per-slice throughput;
  - PRB share per robot (MAC stats);
  - time to recover after an outage;
  - control-plane cost (session setup time, extra signalling).

**Pre-registered hypotheses:**
- H1: under L2, N2 ≥ N1 in critical readiness.
- H2: N3 > N1 in R_all, because video is no longer starved by over-shaping.
- H3: under L1, no difference (slicing costs nothing).

## 5. Phases and checkpoints

| # | Work | Time | Checkpoint (go/no-go) |
|---|---|---|---|
| 0 | Full backup | done 1 Dec | `backups/full_20261201/` |
| 0b | Hardware check: memtest86+ overnight, BIOS update | 1 night | 0 errors. Seven hard crashes in j1 make this a must before a new campaign. |
| 1 | Core slices on **one** stack: `configs/open5gs_slices/`, subscriber records, ogstun3–5 | ½ day | AMF accepts the NSSAI. SMF assigns 10.47.x. |
| 2 | One UE, four sessions: `nrue_*_slices.conf` | ½ day | Four TUNs in the robot's netns. The CU log shows separate DRBs and the 5QI→LC priority. |
| 3 | Mechanism test with iperf: saturate eMBB, ping/C2 on URLLC, single and shared DRB | ½ day | C2 delay under load is clearly lower on its own DRB. If not, **stop and rethink** before any campaign. |
| 4 | Runner integration: per-flow binding to the slice TUN (C2/telemetry/sensors/video), `--net {shared,sliced}`, per-slice logging; four robots; watchdog reattach with four sessions | 1–2 days | Two clean 20-min smoke missions per mode. Reattach restores all four sessions. |
| 5 | (Optional R2) slice-aware UL/DL policy in the DU | 2–3 days | Unit trace shows the PRB split honoured. |
| 6 | Freeze j2 (FREEZE.json hashes), queue, run | ~3 days | Same audit as j1: crash filter, valid-run count. |
| 7 | Analysis: `journal_analyse.py`-style report, Holm family, figures | 1 day | Numbers into a new report file. |

Before campaign start: about 4–5 working days without R2, 7–8 with R2. Phases 1–5 use one
stack, interactively. The 65-h campaign then runs on both stacks.

## 6. Risks

- **OAI UE with four sessions** may be unstable: re-registration, TUN naming, the
  watchdog reattach path. Phase 2/4 checks this early. Fallback: two sessions
  (URLLC + eMBB).
- **The URLLC DRB on a weak link still shares the robot's uplink grant.** LCP orders
  flows inside the grant but cannot create capacity. Expect gains in delay and
  readiness, not in total throughput.
- **5QI 82 (delay-critical GBR)** may be rejected by Open5GS or OAI. Fallback: 5QI 80
  (non-GBR, also gets a dedicated DRB).
- **The RLC buffer cap patch** (`nr_rlc_oai_api.c`) applies per RLC entity. With four
  DRBs, the total UE buffer is up to four times larger. Check this in phase 3.
- **Hardware:** the PC crashed seven times in j1. Hardware check first.

## 7. Decisions for the user

1. Flow→slice mapping: are LiDAR and thermal on MIoT (as above), or on URLLC?
2. Scope: core + LCP only (N1–N3), or also the DU scheduler patch (R2)?
3. Size: core design (180 missions, about 65 h) or minimal (40 missions, about 15 h)?
4. Placement: AI-Full only, or AI-Full and B2?
5. Destination: a revised TNSM manuscript (slicing as a result), or the thesis chapter
   and a separate short paper?
