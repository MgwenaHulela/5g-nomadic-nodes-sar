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
  # Guards (16 Nov): a memory leak ran the PC out of memory at 01:41, the core
  # broke and the workers burned 66 jobs as STACK_FAILED. Stop instead.
  memav=$(awk '/MemAvailable/ {print int($2/1048576)}' /proc/meminfo)
  if (( memav < ${SAR_MIN_MEM_GB:-6} )); then log "only ${memav} GB memory available — exiting (guard)"; break; fi
  if (( ${fails_in_row:-0} >= ${SAR_MAX_FAILS_IN_ROW:-3} )); then log "${fails_in_row} bring-ups failed in a row — exiting (guard)"; break; fi
  # Frozen phases (journal, 23 Nov; scripts/mission/freeze.py): a changed model,
  # policy or stack file stops the worker BEFORE it claims a job.
  frozen_bad=""
  for ph in $QUEUES; do
    if [[ -f "$Q/$ph/FREEZE.json" ]] && ls "$Q/$ph/pending"/*.job >/dev/null 2>&1; then
      msg=$(python3 scripts/mission/freeze.py check "$ph" 2>&1) || frozen_bad="$ph: $msg"
    fi
  done
  [[ -n "$frozen_bad" ]] && { log "$frozen_bad — exiting (freeze guard)"; break; }
  JOB=$(claim) || { log "queue empty — exiting"; break; }
  unset RUN_ID WORLD MISSION POLICY SEED RUBBLE_DB DURATION SPLIT COND UE_ANT_M AI_MODEL
  # shellcheck disable=SC1090
  source "$JOB"
  D="logs/g3runs/$RUN_ID"; mkdir -p "$D"
  log "=== $RUN_ID ($COND, $MISSION, $POLICY, seed $SEED, ${DURATION}s, $SPLIT) ==="
  export SAR_WORLD="$WORLD" SAR_SPLIT="$SPLIT" SAR_MIDHAUL=radio SAR_CHANNEL=flat SAR_UAV=px4 \
         SAR_SEED="$SEED" SAR_RUBBLE_DB="$RUBBLE_DB" SAR_SENSORS=on SAR_VIDEO="$VIDEO"
  # optional per-job settings (journal E2/E5, 23 Nov); absent = the code defaults
  if [[ -n "${UE_ANT_M:-}" ]]; then export SAR_UE_ANT_M="$UE_ANT_M"; else unset SAR_UE_ANT_M; fi
  if [[ -n "${AI_MODEL:-}" ]]; then export SAR_AI_MODEL="$PWD/$AI_MODEL"; else unset SAR_AI_MODEL; fi
  up=0
  for attempt in 1 2; do
    # A bring-up killed by the 900 s timeout leaves its setsid PX4 running; the
    # next bring-up then finds "PX4 server already running" and hangs (16 Nov,
    # stack 1 lost 3 jobs). Clear leftover PX4 in THIS stack's netns only.
    myns=$(readlink /proc/self/ns/net)
    for pid in $(pgrep -f "px4_sitl_default/bi[n]/px4" 2>/dev/null); do
      if [[ "$(readlink /proc/$pid/ns/net 2>/dev/null)" == "$myns" ]]; then
        log "  stale PX4 pid $pid in this stack — killing"; kill -9 "$pid" 2>/dev/null
      fi
    done
    rm -f /tmp/px4_lock-0 /tmp/px4-sock-0 2>/dev/null
    if timeout 900 bash start_full_stack.sh > "$D/stackup_$attempt.log" 2>&1; then up=1; break; fi
    log "  bring-up attempt $attempt failed: $(grep -m1 -E 'FATAL|ABORT' "$D/stackup_$attempt.log")"
  done
  verdict=""
  if [[ $up -ne 1 ]]; then
    verdict="STACK_FAILED"
    fails_in_row=$(( ${fails_in_row:-0} + 1 ))
  else
    fails_in_row=0
    # a leftover mavsdk_server from bring-up's takeoff can still hold the
    # MAVLink port and hijack the run's PX4 link (15 Nov): wait, then clear it
    for i in $(seq 30); do ss -ulpn 2>/dev/null | grep -q ':14601 ' || break; sleep 1; done
    if ss -ulpn 2>/dev/null | grep -q ':14601 '; then
      for pid in $(ss -ulpn 2>/dev/null | grep ':14601 ' | grep -o 'pid=[0-9]*' | cut -d= -f2); do
        log "  stale MAVLink holder pid $pid ($(cat /proc/$pid/comm 2>/dev/null)) — killing"; kill "$pid" 2>/dev/null
      done; sleep 2
    fi
    t0=$(date +%s)
    timeout $((DURATION + 600)) python3 scripts/mission/mission_runner.py --mission "$MISSION" \
      --policy "$POLICY" --duration "$DURATION" --seed "$SEED" --run-id "$RUN_ID" > "$D/mission.log" 2>&1
    rc=$?
    tail -3000 /tmp/ch_bridge.log > "$D/ch_bridge.log" 2>/dev/null
    tail -500 /tmp/kinematic_ground.log > "$D/kinematic.log" 2>/dev/null
    tail -500 /tmp/midhaul_shaper.log > "$D/midhaul_shaper.log" 2>/dev/null
    cp /tmp/video_*.csv /tmp/video_rate_*.csv "$D/" 2>/dev/null       # per-robot video + rate control
    cp "logs/summary_$RUN_ID.json" "logs/ext_$RUN_ID.csv" "logs/ctrl_$RUN_ID.csv" "$D/" 2>/dev/null   # journal metrics
    [[ -f "logs/summary_$RUN_ID.json" ]] || verdict+="NO_SUMMARY;"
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
