# CU on the ground, DU on the UAV: the midhaul radio (14 Nov 2026)

`SAR_MIDHAUL=radio` (needs `SAR_SPLIT=cudu`) makes the split physical:

- **On the UAV:** the DU and radio unit (the RF already radiates from the UAV's position).
- **At the ground station:** the CU, the 5G core and the command post, as a **portable kit**
  the rescue team carries in. Gazebo model `sar_ground_station`:
  - a rugged case holding the CU and core;
  - a battery;
  - a satellite terminal for backhaul;
  - a 3 m tripod mast with a tracking panel antenna facing home.
- **Between them:** F1-C, F1-U and the drone's MAVLink cross a point-to-point radio. Its
  delay, rate and loss follow the geometry every bridge tick (0.5 s). They are no longer a
  fixed netem delay.

The fixed-delay sweep (`scripts/f1_delay.sh`, `run_f1_sweep.sh`) stays available as a
stress test (`SAR_MIDHAUL` unset).

## Where the ground station is

The kit is portable (user decision, 14 Nov). `worlds/sites/ground_station.py` places it the
way a team deploys:

1. They arrive at the **access point**: the nearest drivable OSM road point inside the site.
   If there is none, the site edge on the bearing to the nearest road within 5 km.
2. They walk from there towards the UAV home.
3. They set up at the **first point with DEM line of sight** to the UAV's hover position
   (40 m above home) where the ground is level enough for a tripod (slope ≤ 25° [VERIFY]).

| Site | Access | Kit position | From home | vs home | Walked in |
|---|---|---|---|---|---|
| Platteklip | Tafelberg Road (service) | on the road | 386 m | −294 m | 0 m |
| Drakensberg | site edge towards an unnamed road 3.6 km away | walked in | 377 m | −35 m | 110 m |
| Knysna | forest track | on the track | 9 m | 0 m | 0 m |
| Durban | Umgeni Road (primary) | on the road | 153 m | +6 m | 0 m |
| Open field (no map) | – | default `(-150, 0)`, `SAR_GS_XY=x,y` [VERIFY] | 150 m | 0 m | – |

## Launch pad (`scripts/launch_pad.py`)

The UAV launches from a **level pad on the nearest flat spot** to home: at most 0.4 m of
relief under a 2.4 m pad (about 10°), 4 m clear of the robot spawn points. On 14 Nov, the
x500 spawned straight onto Drakensberg's roughly 50° home slope. It tipped over and PX4
refused to arm, yet the old takeoff check passed: it compared PX4's absolute z, not the
height above ground. The check now requires ≥ 35 m above home ground and < 10 m from home.

| Site | Pad position |
|---|---|
| Open field, Knysna, Durban | at home |
| Platteklip | 31 m away |
| Drakensberg | 55 m away, 31 m above home |

PX4's origin is the pad. The takeoff climbs above the pad, then flies to the hover point over
home. A battery swap lands back on the pad. The swap also had an altitude bug, now fixed: it
re-took-off to the **absolute** resume height (on Platteklip that meant 364 m above the
pad). It had never triggered, because runs were shorter than the time to 25 % battery.

## Link model (`scripts/midhaul.py`)

| Quantity | Model |
|---|---|
| Path gain | Sites: Sionna RT gain from the UAV to the station antenna (terrain, reflections, diffraction) at the stack carrier, scaled to 5.8 GHz by free-space frequency scaling. Other worlds: free space plus the world's own blocking loss. |
| SNR | P_tx + G_uav + G_gs + gain − (−174 + 10 log B + NF) |
| Rate | Highest 802.11ac VHT40 2-stream MCS whose SNR threshold is met, × MAC efficiency |
| Loss | 0 above the MCS0 threshold + 2 dB; ramps to 100 % at threshold − 2 dB (link down) |
| Delay | Radio latency + d/c |
| Queue | 500 packets (`SAR_MH_QUEUE_PKTS`) |

One netem band carries both directions, so the rate is shared like a half-duplex radio.

Assumed parameters, every one [VERIFY] and overridable by env:

| Parameter | Value | Env variable |
|---|---|---|
| Carrier | 5.8 GHz | `SAR_MH_FREQ_HZ` |
| Bandwidth | 40 MHz | `SAR_MH_BW_HZ` |
| Transmit power | 20 dBm per side | `SAR_MH_PTX_DBM` |
| UAV antenna | 3 dBi omni | `SAR_MH_G_UAV_DBI` |
| Station antenna | 14 dBi tracking panel | `SAR_MH_G_GS_DBI` |
| Noise figure | 7 dB | `SAR_MH_NF_DB` |
| Mast (portable tripod) | 3 m | `SAR_MH_MAST_M` |
| Radio latency | 2 ms one-way | `SAR_MH_LATENCY_MS` |
| MAC efficiency | 0.65 | `SAR_MH_MAC_EFF` |
| MCS SNR thresholds | in `midhaul.py` | – |

Each run's `setup_*.json` records them under `midhaul`. Its tag gets `-mhradio`.

Pipeline:
1. `channel_bridge.py` computes the link and writes `/tmp/sar_midhaul.json`, plus a row in
   `logs/midhaul_log.csv`.
2. `scripts/midhaul_shaper.py` (root) applies it with `tc qdisc change … netem delay rate
   loss`.
3. `start_full_stack.sh` fails unless the shaper has applied a rate.

## First checks (14 Nov, namespaced stacks)

- **Open field:** station 153 m from the UAV, SNR 36.6 dB, MCS 9, 234 Mb/s, 2.0 ms.
- **Platteklip:** 503 m slant, and Sionna finds **line of sight** from Tafelberg Road to the
  hover point. Gain −101.6 dB (free space at 5.8 GHz: −101.8), SNR 26.3 dB, MCS 7,
  175 Mb/s.
- **Link budget at other distances (free space):** 3.6 km still gives MCS 1 (35 Mb/s). Any
  blocked path with 20–30 dB excess loss takes the link down.

How OAI handles F1 outages (open field, all four robots attached; shaper paused, netem at
100 % loss, then restored):

| Outage | During | After restore |
|---|---|---|
| 10 s | – | all 4 robots up within 5 s; no F1/SCTP events logged |
| 60 s | 100 % ping loss (alpha, bravo), confirmed by netem drop counters | all 4 robots up within 5 s; no F1/SCTP events logged |
| 7 min | (as above) | all 4 robots up within 5 s; no F1/SCTP events logged |

OAI's F1 survived a 7-minute total cut. So in this stack, a midhaul outage costs service for
exactly its duration and no longer. A production DU might bar its cell after losing F1 for a
long time; OAI at this commit does not. Name this as a limitation if long outages matter.

Recheck after the portable kit and the launch pad (3 m mast):
- **Platteklip:** 509 m, LoS, SNR 27.9 dB, MCS 7.
- **Drakensberg:** 383 m, LoS, SNR 28.7 dB, MCS 7.

## What this changes for experiments

The UAV now has a **second link to keep: to the ground station**, not only to the robots. A
placement that serves the robots but loses line of sight to the station takes down the whole
cell once the outage outlasts SCTP. The placement layer's "where to fly" question becomes
two-sided, which is the realistic constraint for a UAV-borne DU.
