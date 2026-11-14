#!/usr/bin/env bash
# F1-delay sweep for the CU/DU split (upgrade 1 validation).
#
# Every run is a hover mission like the lab's arm A (UAV held at 0,0,40 m for
# the whole run) in the open field, adaptive uplink cap, one fixed seed, radio
# thread pinned (restart_ran.sh default), so runs differ ONLY in gNB layout
# and F1 one-way delay:
#
#   mono            single gNB (the reference)
#   cudu 0 ms       CU/DU split, no added delay  (should match mono)
#   cudu 2/5/10/20  CU/DU split with F1 delay (scripts/f1_delay.sh)
#
# Hover comes from research mode's phase 1 (static gNB) lasting past the end
# of the run, NOT from the planner's arm A: the planner needs the surrogate
# models in logs/ml/, which are lab data not on this PC. Each run's action
# log must show the gNB holding and never walking.
#
# The delay values are a sweep, not a claim about any real UAV midhaul.
# Order is interleaved so delay is not confounded with time / stack drift.
# These runs are a NEW SETUP (new PC, pinned, maybe split): never pool them
# with the 17 lab-PC runs. Their run IDs carry the setup tag (run_setup.py).
#
#   setsid nohup ./run_f1_sweep.sh > logs/f1_sweep.out 2>&1 < /dev/null &
#   F1_SWEEP_DUR=300 F1_SWEEP_ORDER="cudu 5" ./run_f1_sweep.sh   # dry run
#   touch logs/f1_sweep.STOP               # stop cleanly between runs
set -uo pipefail
cd "$(dirname "$0")"

DUR="${F1_SWEEP_DUR:-1800}"
SEED="${F1_SWEEP_SEED:-1794000001}"     # lab open-field seed 1
WORLD="${F1_SWEEP_WORLD:-sar_open_field}"
# The final test runs on the REALISTIC stack (upgrades 1-5): flat fading,
# PX4 flight, rate-adaptive MOBDrone video and robot sensors. Adaptive video
# carries its own rate controller, so the kernel uplink cap stays off (the
# campaign refuses both together). Override any of these by exporting them.
export SAR_CHANNEL="${SAR_CHANNEL:-flat}"
export SAR_UAV="${SAR_UAV:-px4}"
export SAR_VIDEO="${SAR_VIDEO:-adaptive:traces/mobdrone_lad.ladder.json}"
export SAR_SENSORS="${SAR_SENSORS:-on}"
UL_CAP="${SAR_UL_CAP:-off}"
STAMP=$(date +%Y%m%d_%H%M%S)
LOG="logs/f1_sweep_${STAMP}.log"
RUNS="logs/f1_sweep_${STAMP}_runs.csv"
STOP=logs/f1_sweep.STOP
log(){ echo "[$(date +%F_%T)] $*" | tee -a "$LOG"; }

# layout delay_ms
ORDER=(
  "cudu 0" "cudu 10" "mono 0" "cudu 2" "cudu 20" "cudu 5"
)
# F1_SWEEP_ORDER="cudu 5;mono 0" runs only these (for dry runs).
if [[ -n "${F1_SWEEP_ORDER:-}" ]]; then IFS=';' read -r -a ORDER <<< "$F1_SWEEP_ORDER"; fi

[[ -n "${SAR_SUDO_PASS:-}" ]] || sudo -n true 2>/dev/null || { echo "FATAL: export SAR_SUDO_PASS"; exit 1; }
rm -f "$STOP"
echo "i,layout,f1_delay_ms,world,seed,campaign_dir,setup_tag,rc,rows,checks" > "$RUNS"
P1=$((DUR + 600))    # phase 1 (hover) outlasts the run: no phase 2
log "=== F1 sweep: ${#ORDER[@]} runs x ${DUR}s, $WORLD, seed $SEED, hover 0,0,40 m (phase 1 = ${P1}s); channel $SAR_CHANNEL, uav $SAR_UAV, video $SAR_VIDEO, sensors $SAR_SENSORS, ul cap $UL_CAP ==="

i=0
for spec in "${ORDER[@]}"; do
  if [[ -f "$STOP" ]]; then log "STOP file found — ending sweep before run $((i+1))"; break; fi
  i=$((i+1)); set -- $spec; LAYOUT=$1; DELAY=$2
  log "--- run $i/${#ORDER[@]}: $LAYOUT, F1 delay ${DELAY} ms ---"

  # The qdisc on lo survives stack restarts, so set it first: F1 setup then
  # also happens under the delay. 0 removes it entirely.
  scripts/f1_delay.sh set "$DELAY" >>"$LOG" 2>&1 || { log "  f1_delay.sh failed — skipping run"; continue; }

  SAR_SPLIT=$LAYOUT SAR_POLICY=two_phase SAR_SEED=$SEED SAR_UL_CAP=$UL_CAP \
    ./run_research_campaign.sh "$DUR" "$P1" "$WORLD" >>"$LOG" 2>&1
  rc=$?

  D=$(ls -dt logs/campaign_* 2>/dev/null | head -1)
  R="$D/${WORLD}_research.log"
  ROWS=$(( $(wc -l < "$D/$WORLD.csv" 2>/dev/null || echo 1) - 1 ))
  scripts/f1_delay.sh status > "$D/f1_delay_status.txt" 2>&1
  RID=$(grep -oP '\[research\] run_id=\K\S+' "$R" 2>/dev/null | head -1)
  SJ="logs/setup_${RID}.json"
  [[ -f "$SJ" ]] && cp "$SJ" "$D/"
  TAG=$(python3 -c "import json,sys; print(json.load(open(sys.argv[1]))['setup_tag'])" "$SJ" 2>/dev/null)

  checks=""
  A="$D/${WORLD}_actions.csv"
  if ! grep -q ',hold,' "$A" 2>/dev/null || grep -q ',walk,' "$A" 2>/dev/null; then
    checks+="HOVER_NOT_CONFIRMED;"
  fi
  CAPN=$(cat "$D/${WORLD}_ulcap.csv" 2>/dev/null | tr -d '\r' | grep -c ',cut$\|,up$\|,up_x2$\|,at_max$\|,hold$')
  if [[ "$UL_CAP" == adaptive ]]; then
    [[ "${CAPN:-0}" -gt 200 ]] || checks+="CAP_NOT_ACTIVE(${CAPN:-0});"
  fi
  python3 - "$SJ" "$LAYOUT" "$DELAY" <<'EOF' || checks+="SETUP_MISMATCH;"
import json, sys
j = json.load(open(sys.argv[1])); want_layout, want_ms = sys.argv[2], float(sys.argv[3])
ok = (j["gnb_layout_running"] == want_layout and not j["layout_mismatch"]
      and (want_layout == "mono" or float(j["f1_delay_ms_one_way"]) == want_ms)
      and j["radio_thread_cpu_affinity"] not in (None, ""))
sys.exit(0 if ok else 1)
EOF
  if [[ "$DELAY" != 0 ]] && grep -E "dropped [1-9]" "$D/f1_delay_status.txt" >/dev/null; then
    checks+="QDISC_DROPS;"
  fi
  [[ "$ROWS" -gt 0 ]] || checks+="NO_ROWS;"
  # ploss 0 on most rows = channel bridge not applying loss (AWGN, no
  # fading): the run looks perfect and is void (14 Nov open field, 5 ms).
  if [[ "$ROWS" -gt 0 ]]; then
    python3 - "$D/$WORLD.csv" <<'EOF' || checks+="PLOSS_ZERO;"
import sys, pandas as pd
d = pd.read_csv(sys.argv[1], low_memory=False)
z = (d[[f"{c}_ploss_dB" for c in "abcd"]] == 0).values.mean()
sys.exit(0 if z < 0.5 else 1)
EOF
  fi
  log "  done rc=$rc dir=$D tag=${TAG:-?} rows=$ROWS checks=${checks:-OK}"
  [[ -z "$checks" ]] || log "  *** run $i is NOT COMPARABLE: $checks ***"
  log "  watchdog: recovered=$(grep -c 'rlf_recovered after' "$R" 2>/dev/null)" \
      "failed=$(grep -c 'reattach_failed after' "$R" 2>/dev/null)" \
      "self_recovered=$(grep -c 'recovered on its own' "$R" 2>/dev/null)" \
      "aborts=$(grep -c 'ABORTING' "$R" 2>/dev/null)"
  echo "$i,$LAYOUT,$DELAY,$WORLD,$SEED,$D,${TAG:-},$rc,$ROWS,${checks:-OK}" >> "$RUNS"
done

scripts/f1_delay.sh clear >>"$LOG" 2>&1
log "=== F1 sweep COMPLETE — runs listed in $RUNS ==="
