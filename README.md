# 5G Nomadic Nodes for Multi-Robot Search and Rescue

An end-to-end emulation testbed in which a **UAV carries a 5G base station** and serves
a team of **four search-and-rescue ground robots**, together with a **terrain-blind AI
controller** that decides where the UAV should fly so that every robot stays ready for
duty.

The 5G protocol stack really runs: the OpenAirInterface (OAI) gNB is split into a
central unit (CU) on the ground and a distributed unit (DU) on the UAV, and four OAI UEs
attach through an Open5GS core. Only the radio channel and the UAV-to-ground midhaul are
modelled. Robots, UAV and terrain run in Gazebo Harmonic with PX4 software-in-the-loop.

> MSc research, Electrical Engineering (Telecommunications), University of Cape Town.<br>
> Supervisor: Dr. Joyce Mwangama. Funding: Telkom-NRF FutureTech Programme, DIGITAfrica (Horizon Europe).

![Four simulated worlds in Gazebo Harmonic: rural, urban, forest and hilly](docs/img/worlds_overview.jpg)

<sub>The four evaluation worlds, rendered by Gazebo Harmonic (left to right, top to
bottom): rural, urban, forest and hilly. A fifth condition, *damaged*, is the urban world
with collapsed buildings and 0 to 30 dB of extra rubble loss.</sub>

---

## The idea in one paragraph

After a disaster there may be no mobile network. A drone with a 5G cell can bring one,
but where the drone hovers decides which robots stay connected, and in a damaged area
there is usually no reliable map of buildings, trees or hills. The controller in this
repository is **terrain-blind**: it never sees a map, a terrain label or a path-loss
value. It predicts, from network measurements and candidate positions only, whether each
robot will still meet its service requirements (command and control, telemetry, sensor
data and video) 20 seconds from now, and moves the UAV to keep **all four robots** ready
at the same time, while protecting the wireless link between the UAV and the ground.

## System

![Architecture: ground CU and core, aerial DU, four robot UEs, controller and PX4](docs/img/architecture.png)

| Part | What is used |
|---|---|
| Radio access | OAI 5G NR SA, band n78 at 3319.68 MHz, 30 kHz SCS, 106 PRB, 5 ms TDD, OAI RF simulator |
| RAN split | OAI CU on the ground, OAI DU on the UAV, F1 over a modelled 5.8 GHz midhaul (delay, loss and rate from UAV position) |
| Core | Open5GS 2.8.0 with MongoDB |
| Channel | 3GPP TR 38.901 (RMa, UMa, UMi) with ITU-R P.526 diffraction and P.833 vegetation loss, driven by the Gazebo geometry |
| UAV | PX4 x500 quadrotor, PX4 SITL |
| Robots | Four ground robots, each with an OAI UE, C2, telemetry, LiDAR, thermal and adaptive video streams |
| Simulator | Gazebo Harmonic and ROS 2 Humble |
| Controller | LightGBM readiness predictor (19 features, no terrain inputs) + constrained 3-D placement with a midhaul guard, optional Gaussian-process correction |
| Scale | Several isolated stacks in Linux network namespaces run missions in parallel on one PC |

![Close-ups in Gazebo: the UAV over the urban world, a collapsed building, the ground station kit in the forest](docs/img/worlds_closeups.jpg)

<sub>Close-ups: the x500 UAV hovering over the urban world, a collapsed building in the
damaged world, and the portable ground station (antenna mast and CU kit) in the forest
clearing.</sub>

## Results

540 missions of 20 minutes each, in 8 conditions, with 10 paired seeds per policy and
condition (same robot routes and shadowing for every policy). The main metric is
**all-robot duty readiness**: the share of mission time in which all four robots meet
their service requirements at the same time.

![All-robot duty readiness per condition for B0, B1, B2, AI-Offline and AI-Full](docs/img/result_readiness.png)

| Policy | What it does |
|---|---|
| **B0** | Hovers 40 m above the deployment point and never moves |
| **B1** | Follows the centroid of the robots at 40 m |
| **B2** | B1 plus the same midhaul guard as the AI (the main baseline) |
| **AI-Offline / AI-Full** | The terrain-blind controller, without / with online Gaussian-process correction |

Mean all-robot duty readiness (%), 10 missions per cell:

| Condition | B0 hover | B2 | AI-Full |
|---|---|---|---|
| Rural | 82.8 | 89.7 | 90.7 |
| Urban | 18.4 | 28.9 | **49.2** |
| Forest | 11.5 | 21.8 | **49.8** |
| Hilly | 74.6 | 56.6 | **81.7** |
| Damaged, 30 dB rubble | 6.9 | 8.5 | 9.0 |

Main findings:

- **Cluttered terrain:** AI-Full beats the midhaul-protected baseline B2 by 20.3, 28.0
  and 25.1 percentage points in urban, forest and hilly terrain. The forest gain holds
  after Holm correction over the eight conditions (p = 0.016); the urban and hilly gains
  are large but not confirmatory with ten seeds.
- **Moving helps, if it is done well:** AI-Full beats a hovering UAV in all eight
  conditions. In hilly terrain, simply following the robots does not beat hovering
  (B1 −18.8 pp, B2 −18.0 pp), while both learned controllers do (AI-Full +7.1 pp,
  AI-Offline +12.7 pp).
- **No map needed:** without any map, AI-Full reaches 68 to 87 % of the gain of a
  map-aware reference placement, and models trained without the test world keep 53 to
  80 % of the gain.
- **The limit:** under heavy rubble loss no placement helps much (gains of at most
  2.8 pp over B2). The robots' link budget, not the UAV position, is the bottleneck.

![Paired effect of AI-Full minus B2 per condition, with Holm-adjusted p-values](docs/img/result_effects.png)

![Readiness as extra rubble loss grows from 0 to 30 dB](docs/img/result_rubble.png)

The full analysis, per-run metrics and statistics are in [`paper/journal/results/`](paper/journal/results/)
(`journal_per_run.csv`, `journal_contrasts.csv`, `journal_holm_primary.csv`,
`model_card.md`).

**Limitations.** Everything here is emulation: protocol stacks and flight are software,
the channels are models. The 3GPP channel model does not cover antennas below 1.5 m, so
the near-ground propagation of real robot antennas is only partly represented. A field
test with real hardware is the next step.

## Repository layout

```
start_full_stack.sh        bring up one full stack: core, CU/DU, UEs, Gazebo, PX4, channel bridge
restart_ran.sh             restart the RAN in the required order
channel_bridge.py          Gazebo geometry -> channel model -> OAI RF simulator
verify_stack.sh            health check of a running stack
view_gui.sh                attach the Gazebo GUI to a running (headless) stack
install_requirements.sh    install the external stacks (see docs/INSTALL.md)

scripts/
  g3_channel.py, channel3gpp.py      3GPP 38.901 + ITU-R P.526/P.833 channel
  midhaul.py, midhaul_shaper.py      modelled 5.8 GHz F1 midhaul (netem)
  sync_assist.py                     UE re-acquisition assist
  adaptive_uplink_cap.py             delay-adaptive uplink cap
  video_streams.py, sensor_streams.py  robot traffic (video, LiDAR, thermal, telemetry)
  uav_px4.py                         PX4 control of the UAV
  stack_ns/stackctl.sh               isolated parallel stacks in network namespaces
  ai/                                features, training, leave-one-world-out models, policy
  mission/                           mission runner, job queue, freeze, analysis, tables, figures

worlds/g3/                 the four 3GPP worlds (rural, urban, forest, hilly), generator and renderer
oai_configs/, oai_patches/ OAI configuration and the local OAI patch
paper/journal/             journal manuscript, results and model card
paper/                     conference paper sources
thesis/                    thesis sources
docs/                      design notes, runbooks and test reports
```

## Running it

1. **Install** the external stacks and set up the repository: [`docs/INSTALL.md`](docs/INSTALL.md).
2. **Start a stack** (isolated in its own network namespace):
   ```bash
   scripts/stack_ns/stackctl.sh up 1
   ```
3. **Run one mission** inside it, for example the AI controller in the forest world:
   ```bash
   scripts/stack_ns/stackctl.sh exec 1 \
     'SAR_WORLD=sar_g3_forest python3 scripts/mission/mission_runner.py \
        --mission sweep --policy ai --duration 1200 --seed 1 --run-id demo1'
   ```
   Policies: `hover` (B0), `centroid` (B1), `centroid_mh` (B2), `ai_offline`, `ai`, `oracle`.
4. **Run a campaign**: queue jobs with `scripts/mission/make_queue.py`, freeze the code
   with `scripts/mission/freeze.py`, and start one `scripts/mission/worker.sh` per stack
   (see the script headers).
5. **Analyse**:
   ```bash
   python3 scripts/mission/journal_analyse.py
   python3 scripts/mission/journal_holm.py
   python3 scripts/mission/journal_tables_v3.py
   python3 scripts/mission/journal_figs_v3.py
   ```

More detail: [`docs/PARALLEL_STACKS.md`](docs/PARALLEL_STACKS.md),
[`docs/WORLDS_RUNBOOK.md`](docs/WORLDS_RUNBOOK.md),
[`docs/MIDHAUL_GROUND_CU.md`](docs/MIDHAUL_GROUND_CU.md),
[`docs/NEW_EXPERIMENT_METRICS_AND_MODEL.md`](docs/NEW_EXPERIMENT_METRICS_AND_MODEL.md).

## Publications

- Makhubela, Mwangama, Nemaangani and Sachan, "Terrain-Aware Positioning of
  UAV-Mounted Nomadic 5G Nodes for Search-and-Rescue Robotics," in *Proc. SATNAC 2026*.
- Journal manuscript on the terrain-blind controller: in preparation.

## Data

Raw per-second logs of all 540 missions are too large for git and will be archived
separately with a DOI. Per-run summaries and all statistics are in
[`paper/journal/results/`](paper/journal/results/).

## License

MIT, see [`LICENSE`](LICENSE).
