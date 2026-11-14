#!/usr/bin/env bash
# Final test (14 Nov night): single gNB vs CU/DU split + F1-delay sweep on the
# realistic stack, open field THEN Platteklip, one after the other (never two
# campaigns on one stack). Each sweep: mono, cudu 0/2/5/10/20 ms, hover,
# 30 min per run, one seed. Detached:
#   setsid nohup ./run_final_test.sh > logs/final_test.out 2>&1 < /dev/null &
# Stop cleanly between runs: touch logs/f1_sweep.STOP
set -uo pipefail
cd "$(dirname "$0")"
export F1_SWEEP_DUR="${F1_SWEEP_DUR:-1800}"
for W in sar_open_field sar_site_platteklip; do
  if [[ -f logs/f1_sweep.STOP ]]; then echo "[$(date +%F_%T)] STOP file — not starting $W"; break; fi
  echo "[$(date +%F_%T)] === final test: $W ==="
  F1_SWEEP_WORLD="$W" ./run_f1_sweep.sh
  echo "[$(date +%F_%T)] === $W done (runs list: $(ls -t logs/f1_sweep_*_runs.csv | head -1)) ==="
done
echo "[$(date +%F_%T)] === FINAL TEST COMPLETE ==="
