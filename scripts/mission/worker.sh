#!/usr/bin/env bash
# worker.sh — run queued missions inside ONE stack until the queue is empty.
#
#   scripts/stack_ns/stackctl.sh exec 1 'setsid nohup scripts/mission/worker.sh > logs/worker.out 2>&1 < /dev/null &'
#   touch ~/sar_queue/STOP        stop all workers between runs
#   touch ~/sar_queue/STOP_s1     stop stack 1's worker between runs
#
# Jobs: ~/sar_queue/pending/*.job (scripts/mission/make_queue.py), claimed in
# name order by an atomic mv, so two stacks never take the same run. Every
# run gets a FRESH stack bring-up (clean RAN, channel seeded with the run's
# seed, PX4 re-launched): runs are independent. Results stay in the stack's
# logs/ (logs/stacks/s<K>/ on the host); each run also gets
# logs/g3runs/<run_id>/ with its console logs and a verdict. Finished jobs move
# to done/ or failed/ with the verdict appended.
set -uo pipefail
cd "$(dirname "$0")/../.."
# Each phase has its own queue (~/sar_queue/<phase>/{pending,running,done,
# failed}); SAR_QUEUES lists the phases this worker serves, in priority order
# (e.g. stack 1 "baseline explore", stack 2 "explore baseline").
Q="$HOME/sar_queue"
QUEUES="${SAR_QUEUES:-smoke baseline explore ai ablation mono}"
for ph in $QUEUES; do mkdir -p "$Q/$ph"/{pending,running,done,failed}; done
K="${SAR_STACK_ID:-0}"
VIDEO="${SAR_VIDEO:-adaptive:traces/mobdrone_lad.ladder.json}"
log() { echo "[$(date +%F_%T)] [s$K] $*" | tee -a "$Q/worker_s$K.log"; }

claim() {
  local f ph
  for ph in $QUEUES; do
    for f in $(ls "$Q/$ph/pending" 2>/dev/null | sort); do
      if mv "$Q/$ph/pending/$f" "$Q/$ph/running/s${K}_$f" 2>/dev/null; then
        echo "$Q/$ph/running/s${K}_$f"; return 0
      fi
    done
  done
  return 1
}

# Pin this worker (and so the mission runner and any UE its watchdog
# re-attaches) off every stack's radio CPU, as restart_ran.sh does for the
# UEs it starts.
source scripts/cpu_pin.env
sar_pin_self >/dev/null || { echo "cpu pinning failed"; exit 1; }
log "worker up (stack s$K), queues: $QUEUES"
while true; do
  [[ -f "$Q/STOP" || -f "$Q/STOP_s$K" ]] && { log "STOP file — exiting"; break; }
  JOB=$(claim) || { log "queue empty — exiting"; break; }
  unset RUN_ID WORLD MISSION POLICY SEED RUBBLE_DB DURATION SPLIT COND
  # shellcheck disable=SC1090
  source "$JOB"
  D="logs/g3runs/$RUN_ID"; mkdir -p "$D"
  log "=== $RUN_ID ($COND, $MISSION, $POLICY, seed $SEED, ${DURATION}s, $SPLIT) ==="
  export SAR_WORLD="$WORLD" SAR_SPLIT="$SPLIT" SAR_MIDHAUL=radio SAR_CHANNEL=flat SAR_UAV=px4 \
         SAR_SEED="$SEED" SAR_RUBBLE_DB="$RUBBLE_DB" SAR_SENSORS=on SAR_VIDEO="$VIDEO"
  up=0
  for attempt in 1 2; do
    if timeout 900 bash start_full_stack.sh > "$D/stackup_$attempt.log" 2>&1; then up=1; break; fi
    log "  bring-up attempt $attempt failed: $(grep -m1 -E 'FATAL|ABORT' "$D/stackup_$attempt.log")"
  done
  verdict=""
  if [[ $up -ne 1 ]]; then
    verdict="STACK_FAILED"
  else
    t0=$(date +%s)
    timeout $((DURATION + 600)) python3 scripts/mission/mission_runner.py --mission "$MISSION" \
      --policy "$POLICY" --duration "$DURATION" --seed "$SEED" --run-id "$RUN_ID" > "$D/mission.log" 2>&1
    rc=$?
    tail -3000 /tmp/ch_bridge.log > "$D/ch_bridge.log" 2>/dev/null
    tail -500 /tmp/kinematic_ground.log > "$D/kinematic.log" 2>/dev/null
    tail -500 /tmp/midhaul_shaper.log > "$D/midhaul_shaper.log" 2>/dev/null
    cp /tmp/video_*.csv /tmp/video_rate_*.csv "$D/" 2>/dev/null       # per-robot video + rate control
    rows=$(( $(wc -l < "logs/mission_$RUN_ID.csv" 2>/dev/null || echo 1) - 1 ))
    # the 3GPP channel must have been APPLIED during the run (the 14 Nov void run)
    chan=$(python3 - "$t0" <<'EOF'
import csv, sys
from datetime import datetime, timezone
t0 = float(sys.argv[1]); n = 0
try:
    for r in csv.DictReader(open("logs/g3_channel_log.csv")):
        try:
            if datetime.fromisoformat(r["timestamp"]).timestamp() >= t0:
                n += 1
        except ValueError:
            pass
except OSError:
    pass
print(n)
EOF
)
    [[ $rc -eq 0 ]] || verdict+="RC_$rc;"
    [[ $rows -ge $((DURATION * 9 / 10)) ]] || verdict+="SHORT_${rows}rows;"
    [[ ${chan:-0} -gt $((DURATION)) ]] || verdict+="CHANNEL_NOT_APPLIED(${chan:-0});"
    grep -q "ABORTED" "$D/mission.log" && verdict+="ABORTED;"
    verdict="${verdict:-OK}"
    log "  done: rc=$rc rows=$rows channel_rows=$chan -> $verdict"
  fi
  echo "VERDICT=$verdict" >> "$JOB"
  echo "STACK=s$K" >> "$JOB"
  echo "FINISHED=$(date +%F_%T)" >> "$JOB"
  PHQ="$(dirname "$(dirname "$JOB")")"
  if [[ "$verdict" == OK ]]; then mv "$JOB" "$PHQ/done/"; else mv "$JOB" "$PHQ/failed/"; fi
done
log "worker exits"
