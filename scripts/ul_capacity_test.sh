#!/usr/bin/env bash
#
# ul_capacity_test.sh — saturating uplink test on the running stack: every
# robot in SAR_ROBOTS sends iperf3 TCP from its namespace to its own server
# at the same time, while the radio thread (ru_thread) is sampled.
#
#   scripts/ul_capacity_test.sh [seconds] [label]
#
# Writes logs/ulcap_test_<label>_<stamp>.json (new file each call) and prints
# a summary: per-robot and aggregate goodput, and ru_thread CPU %, the CPUs
# it ran on, and its context switches during the test. Read-only towards the
# stack apart from the iperf3 traffic itself. Robots should stand still.
#
set -uo pipefail
SELF_DIR="$(cd "$(dirname "$0")/.." && pwd)"
source "$SELF_DIR/scripts/robots.env"
DUR="${1:-60}"
[[ "$DUR" =~ ^[1-9][0-9]*$ ]] || { echo "FATAL: seconds must be a whole number >= 1 (iperf3 treats 0 as run forever)"; exit 1; }
LABEL="${2:-test}"
OUT="$SELF_DIR/logs/ulcap_test_${LABEL}_$(date +%Y%m%d_%H%M%S).json"
TMP=$(mktemp -d)
trap 'rm -rf "$TMP"' EXIT

asroot() {
  if [[ -n "${SAR_SUDO_PASS:-}" ]]; then echo "$SAR_SUDO_PASS" | sudo -S -p '' "$@"
  else sudo -n "$@"; fi
}

RU_PID="" RU_TID=""
read -r RU_PID RU_TID < <(ps -eLo pid,tid,comm | awk '$3=="ru_thread"{print $1, $2; exit}')
[[ -n "$RU_TID" ]] || { echo "FATAL: no ru_thread — is the gNB/DU up?"; exit 1; }
ru_stat() {  # utime+stime ticks, voluntary, nonvoluntary switches
  local st; st=$(cat "/proc/$RU_PID/task/$RU_TID/stat")
  st=${st##*) }                       # drop "pid (comm) "
  read -r -a f <<< "$st"
  echo "$(( f[11] + f[12] )) $(awk '/^voluntary_ctxt/{v=$2} /^nonvoluntary_ctxt/{n=$2} END{print v, n}' "/proc/$RU_PID/task/$RU_TID/status")"
}
read -r t0 v0 n0 < <(ru_stat); w0=$(date +%s.%N)
echo "ul_capacity_test: ${#ROBOT_NAMES[@]} robot(s), ${DUR}s, label=$LABEL, ru_thread tid=$RU_TID affinity=$(taskset -cp "$RU_TID" | awk -F': ' '{print $2}')"

for r in "${ROBOT_NAMES[@]}"; do
  asroot ip netns exec "${ROBOT_NS[$r]}" iperf3 -c "${ROBOT_TEST_IP[$r]}" -p 5201 \
      -t "$DUR" -J > "$TMP/$r.json" 2> "$TMP/$r.err" &
done
# Sample which CPU ru_thread is on, once a second.
: > "$TMP/psr"
for ((i = 0; i < DUR; i++)); do
  awk '{print $(NF-13)}' <<< "$(cat "/proc/$RU_PID/task/$RU_TID/stat")" >> "$TMP/psr" 2>/dev/null
  sleep 1
done
wait
read -r t1 v1 n1 < <(ru_stat); w1=$(date +%s.%N)

python3 - "$TMP" "$OUT" "$LABEL" "$DUR" "$(echo "$w1 - $w0" | bc)" "$((t1 - t0))" "$((v1 - v0))" "$((n1 - n0))" \
         "$(getconf CLK_TCK)" "${ROBOT_NAMES[*]}" <<'EOF'
import json, sys, collections, pathlib
tmp, out, label, dur, wall, dticks, dvol, dnonvol, hz, robots = sys.argv[1:]
dur, wall, hz = float(dur), float(wall), float(hz)
res = {"label": label, "duration_s": dur, "ru_window_s": wall, "robots": {}}
total = 0.0
for r in robots.split():
    try:
        j = json.loads(pathlib.Path(tmp, f"{r}.json").read_text())
        err = j.get("error")
        mbps = j["end"]["sum_received"]["bits_per_second"] / 1e6 if not err else None
    except Exception as e:
        err, mbps = f"no result: {e}", None
    res["robots"][r] = {"goodput_mbps": mbps, "error": err}
    total += mbps or 0.0
cpus = collections.Counter(pathlib.Path(tmp, "psr").read_text().split())
res["aggregate_mbps"] = total
# ru_thread counters span the whole window (iperf start-up and wind-down
# included), so normalise by its measured length, not by the nominal DUR.
res["ru_thread"] = {"cpu_pct": 100.0 * int(dticks) / hz / wall,
                    "cpus_seen": dict(cpus),
                    "voluntary_switches_per_s": int(dvol) / wall,
                    "nonvoluntary_switches_per_s": int(dnonvol) / wall}
pathlib.Path(out).write_text(json.dumps(res, indent=2) + "\n")
for r, v in res["robots"].items():
    print(f"  {r:8s} {v['goodput_mbps']:6.2f} Mb/s" if v["goodput_mbps"] is not None
          else f"  {r:8s} FAILED: {v['error']}")
print(f"  aggregate {total:6.2f} Mb/s")
ru = res["ru_thread"]
print(f"  ru_thread {ru['cpu_pct']:.1f} % CPU, on CPUs {dict(cpus)}, "
      f"{ru['nonvoluntary_switches_per_s']:.1f} forced / {ru['voluntary_switches_per_s']:.0f} voluntary switches/s")
print(f"  -> {out}")
EOF
