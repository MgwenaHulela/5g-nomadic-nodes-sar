#!/usr/bin/env bash
# Final test on the realistic layout (14 Nov): portable ground station (core,
# and the CU when split) + UAV-borne radio, SAR_MIDHAUL=radio. Single gNB (its
# NG backhaul crosses the UAV-to-ground radio) vs CU/DU split (F1 crosses it),
# 3 seeds, order counterbalanced, hover, 30 min per run, full realistic stack.
# Two sites at once on two namespaced stacks (upgrade 6):
#   s1 = open field, s2 = Platteklip
#
#   scripts/stack_ns/stackctl.sh up 1; scripts/stack_ns/stackctl.sh up 2   # if not up
#   ./run_final_test_radio.sh            # starts both, detached, returns
#   touch logs/stacks/s1/f1_sweep.STOP   # stop a stack cleanly between runs
# Results: logs/stacks/s<K>/f1_sweep_*_runs.csv, campaign_* dirs.
set -uo pipefail
cd "$(dirname "$0")"

if [[ "${1:-}" == inner ]]; then          # runs INSIDE a stack
  W="$2"
  export SAR_MIDHAUL=radio F1_SWEEP_WORLD="$W" F1_SWEEP_DUR="${F1_SWEEP_DUR:-1800}"
  for spec in "1794000001:cudu 0;mono 0" "1794000002:mono 0;cudu 0" "1794000003:cudu 0;mono 0"; do
    [[ -f logs/f1_sweep.STOP ]] && { echo "[$(date +%F_%T)] STOP file — ending"; break; }
    F1_SWEEP_SEED="${spec%%:*}" F1_SWEEP_ORDER="${spec#*:}" ./run_f1_sweep.sh
    [[ -f logs/f1_sweep.STOP ]] && break
  done
  echo "[$(date +%F_%T)] === $W radio final test COMPLETE ==="
  exit 0
fi

X=scripts/stack_ns/stackctl.sh
for k in 1 2; do
  [[ "$($X status)" == *"s$k: up"* ]] || { echo "stack s$k is not up: $X up $k"; exit 1; }
done
$X exec 1 'setsid nohup ./run_final_test_radio.sh inner sar_open_field > logs/final_test_radio.out 2>&1 < /dev/null &'
$X exec 2 'setsid nohup ./run_final_test_radio.sh inner sar_site_platteklip > logs/final_test_radio.out 2>&1 < /dev/null &'
echo "started: logs/stacks/s1/final_test_radio.out (open field), logs/stacks/s2/final_test_radio.out (Platteklip)"
