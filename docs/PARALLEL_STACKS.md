# Parallel stacks (upgrade 6), 14 Nov 2026

Several complete SAR stacks run on one PC at the same time. Each stack has its own Open5GS,
MongoDB, OAI CU/DU and UEs, Gazebo, PX4, channel bridge and robot namespaces. The tooling is
in `scripts/stack_ns/`.

## How it isolates

Each stack runs in its own Linux **network, mount and PID namespaces**. Nothing is renamed:
ports, 127.0.0.x addresses, `/tmp` paths, robot netns names, UE IPs (10.45.0.2–5) and every
config file are exactly as on a single-stack PC. A stack therefore runs the same software and
settings as all earlier runs.

| Resource | Per stack |
|---|---|
| Network | Own loopback (CU/DU/F1, telnet, rfsim, MAVLink, gz-transport, iperf), own `ogstun`, own robot netns, own tc qdiscs (F1 delay) |
| PID | `pgrep`/`pkill` in the stack scripts see only that stack, so one stack's "kill all OAI" cannot hit another |
| Mount | Private `/tmp`, `/run/netns`, `/var/log/open5gs`, `/var/lib/mongodb`, PX4 rootfs; the repo's `logs/` is the stack's own `logs/stacks/s<K>/` |
| Core | The host's `/etc/open5gs/*.yaml` and `/etc/mongod.conf` are used **read-only, unchanged**; the subscribers are restored from a `mongodump` of the host DB. The host's systemd Open5GS and mongod keep running untouched. |
| CPU | Radio thread of stack K on its own CPU (2, 4, 6); every stack's shared pool excludes all three |

The state of stack K is kept in `~/sar_stacks/s<K>/`.

## Use

```bash
scripts/stack_ns/stop_host_stack.sh          # only if a stack runs on the host itself
scripts/stack_ns/stackctl.sh up 1            # core + mongo ready (~10 s)
scripts/stack_ns/stackctl.sh up 2
scripts/stack_ns/stackctl.sh exec 1 'setsid nohup ./run_f1_sweep.sh > logs/f1.out 2>&1 < /dev/null &'
scripts/stack_ns/stackctl.sh exec 2 'F1_SWEEP_WORLD=sar_site_platteklip setsid nohup ./run_f1_sweep.sh > logs/f1.out 2>&1 < /dev/null &'
scripts/stack_ns/stackctl.sh status
scripts/stack_ns/stackctl.sh down 1          # kills everything in the stack
```

Results land in `logs/stacks/s1/`, `logs/stacks/s2/`, and so on. Setup tags gain
`-par<N>s<K>`, and `setup_*.json` records `stack_id`, `parallel_stacks` and
`reserved_radio_cpus`.

Rules:
- Never start a stack on the host (plain `start_full_stack.sh`) while namespaced stacks
  exist. The host PID namespace sees into all of them; `stackctl.sh up` refuses in that
  case.
- "Never two campaigns on one stack" still holds per stack.
- To watch a stack, run the viewer inside it:
  `stackctl.sh exec 1 ./view_gui.sh`.

## Validation (14 Nov)

All tests ran on open field (s1, s3) and Platteklip (s2), with CU/DU, flat fading and PX4 in
5 m/s wind. Every stack passed the full `start_full_stack.sh` gates, including the new
channel-bridge gate.

The uplink-capacity test (`scripts/ul_capacity_test.sh`, 60 s, 4 robots, saturating TCP)
gave:

| Stacks running the test at once | s1 Mb/s | s2 Mb/s | s3 Mb/s |
|---|---|---|---|
| 1 (s1; s2 up but idle) | 27.64, 27.73 | – | – |
| 2 | 27.11, 27.27 | 27.05, 26.98 | – |
| 3 | 25.75, 26.22 | 26.68, 26.41 | 25.25, 24.54 |

The single-stack reference (host, before upgrade 6, flat fading + PX4) was 27.6–28.2 Mb/s.
Under every load, each radio thread stayed on its own CPU at 95 %, with under 1 forced
context switch per second.

Resources:
- 2 idle stacks: load about 9–10 on 24 CPUs, 16 GB of 30 GB RAM.
- 3 idle stacks: load 17, 20 GB.
- 3 stacks under test: load 30, which is oversubscribed.

**Use at most 2 parallel stacks.** They cost about 2 % of uplink capacity; 3 cost 4–11 %.
Even with 2, tag the runs `par2` and do not pool them with single-stack runs unless the
outcome agrees.

## Pitfalls met while building

- **OAI cannot open a config path that contains a space** ("Innocent's Files"). Stacks run
  from the `~/sar_sim` symlink, as the host stack always did.
- **CPU pool:** a pool computed only from the stacks that exist at start-up let stack 1 run
  on stack 2's radio CPU. All radio CPUs are now always reserved.
