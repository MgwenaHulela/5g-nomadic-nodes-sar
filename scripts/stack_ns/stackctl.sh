#!/usr/bin/env bash
# stackctl.sh — several isolated SAR stacks on one PC (upgrade 6).
#
#   scripts/stack_ns/stackctl.sh up 1            # create stack s1 (core + mongo ready)
#   scripts/stack_ns/stackctl.sh exec 1 CMD...   # run CMD inside s1 as you, in the repo
#   scripts/stack_ns/stackctl.sh status
#   scripts/stack_ns/stackctl.sh down 1          # kill everything in s1, delete it
#
# e.g. a campaign in stack 2 (detached; survives this shell):
#   scripts/stack_ns/stackctl.sh exec 2 'setsid nohup ./run_research_campaign.sh 1800 2400 sar_open_field > logs/c.out 2>&1 < /dev/null &'
#
# Each stack has its own network, mount and PID namespaces (stack_init.sh).
# Its files: state in ~/sar_stacks/s<K>/ (tmp, mongo, open5gs logs, PX4
# rootfs); results in the repo's logs/stacks/s<K>/ (the stack sees that dir
# as logs/). Radio-thread CPU per stack: SAR_STACK_RADIO_CPUS (default
# "2 4 6", stack K takes the K-th). Every stack's shared pool excludes ALL
# of these (SAR_RESERVED_CPUS), so no stack ever runs on another's radio CPU.
#
# Never mix: while any namespaced stack exists, do not start a stack on the
# host itself (start_full_stack.sh outside stackctl). The host PID namespace
# sees every stack's processes, so its "kill all OAI" step would hit them.
# `up` refuses while a host-level stack runs (the host's systemd Open5GS and
# mongod are fine: stacks never talk to them).
set -uo pipefail
REPO="$(cd "$(dirname "$0")/../.." && pwd -P)"
# Commands run from a space-free path: OAI cannot open a config whose path
# contains a space ("Innocent's Files"); the host stack always ran via the
# ~/sar_sim symlink for the same reason.
RUN_DIR="$REPO"
[[ "$(readlink -f "$HOME/sar_sim" 2>/dev/null)" == "$REPO" ]] && RUN_DIR="$HOME/sar_sim"
PX4_DIR="${PX4_DIR:-$HOME/PX4-Autopilot}"
ROOT="${SAR_STACKS_DIR:-$HOME/sar_stacks}"
RADIO_CPUS=(${SAR_STACK_RADIO_CPUS:-2 4 6})
ME_UID=$(id -u); ME_GID=$(id -g)

die() { echo "stackctl: $*" >&2; exit 1; }
# SAR_SUDO_PASS (sessions, scripts) or plain sudo, which asks interactively
# in a terminal (e.g. ./view_gui.sh run by hand).
sudo_() {
  if [[ -n "${SAR_SUDO_PASS:-}" ]]; then echo "$SAR_SUDO_PASS" | sudo -S -p '' "$@"; else sudo "$@"; fi
}

check_k() { [[ "${1:-}" =~ ^[1-9]$ ]] || die "stack number must be 1-9 (got '${1:-}')"; }
ns_exists() { ip netns list 2>/dev/null | grep -qw "sar$1"; }

# Host PID of the stack's PID 1 (NSpid "<host> 1").
holder_pid() {
  local p
  for p in $(sudo_ ip netns pids "sar$1" 2>/dev/null); do
    [[ "$(awk '/^NSpid:/{print $NF}' /proc/$p/status 2>/dev/null)" == 1 ]] && { echo "$p"; return 0; }
  done
  return 1
}

# The radio CPUs of ALL possible stacks are reserved, whether or not those
# stacks exist yet: a pool computed from the stacks present at start-up
# would let stack 1 run on stack 2's radio CPU when stack 2 came later.
reserved_cpus() { (IFS=,; echo "${RADIO_CPUS[*]}"); }

host_stack_running() {
  local p hostns
  hostns=$(readlink /proc/1/ns/pid)
  for p in $(pgrep -f "nr-softmodem|nr-uesoftmodem|px4_sitl_default/bin/px4|gz sim -r -s" 2>/dev/null); do
    [[ "$(sudo_ readlink /proc/$p/ns/pid 2>/dev/null)" == "$hostns" ]] || continue
    echo "  host-namespace match: $p $(ps -o args= -p "$p" 2>/dev/null | cut -c1-160)" >&2
    return 0
  done
  return 1
}

cmd_up() {
  local K="$1"; check_k "$K"
  [[ "$K" -le ${#RADIO_CPUS[@]} ]] || die "no radio CPU for stack $K (SAR_STACK_RADIO_CPUS='${RADIO_CPUS[*]}')"
  ns_exists "$K" && die "stack s$K already exists (status / down $K)"
  host_stack_running && die "a stack is running on the HOST (not in a namespace): stop it first
    with scripts/stack_ns/stop_host_stack.sh"
  local S="$ROOT/s$K"
  mkdir -p "$S"/{tmp,open5gs_log,mongo_log,mongo_db,seed} "$REPO/logs/stacks/s$K"
  # PX4 keeps parameters/dataman/logs in its rootfs: one copy per stack.
  if [[ ! -d "$S/px4_rootfs" ]]; then
    cp -a "$PX4_DIR/build/px4_sitl_default/rootfs" "$S/px4_rootfs" || die "PX4 rootfs copy failed"
  fi
  # Subscribers: dumped once from the host core, restored into the stack's own mongod.
  if [[ ! -d "$S/seed/open5gs" ]]; then
    mongodump --quiet --db open5gs --out "$S/seed" || die "mongodump of host open5gs DB failed"
  fi
  sysctl net.ipv4.ip_forward net.ipv4.conf.all.rp_filter net.ipv4.conf.default.rp_filter \
         net.ipv4.conf.all.accept_local net.ipv4.conf.default.accept_local 2>/dev/null \
    | sed 's/ = / /' > "$S/host_sysctls"
  sudo_ chown -R mongodb:mongodb "$S/mongo_db" "$S/mongo_log"
  sudo_ chown -R open5gs:open5gs "$S/open5gs_log"
  sudo_ ip netns add "sar$K" || die "ip netns add sar$K failed"
  sudo_ setsid ip netns exec "sar$K" unshare --pid --fork --mount-proc \
      bash "$REPO/scripts/stack_ns/stack_init.sh" "$K" "$S" "$REPO" "$PX4_DIR" "${OAI_DIR:-$HOME/oai_sar}" \
      > "$S/init.log" 2>&1 < /dev/null &
  local i
  for i in $(seq 1 90); do
    [[ -f "$S/tmp/stack_ready" ]] && break
    grep -q FATAL "$S/init.log" 2>/dev/null && break
    sleep 1
  done
  cat "$S/init.log"
  [[ -f "$S/tmp/stack_ready" ]] || { cmd_down "$K"; die "stack s$K did not come up (log above)"; }
  echo "stack s$K up: radio CPU ${RADIO_CPUS[$((K - 1))]}, reserved $(reserved_cpus), state $S, results $REPO/logs/stacks/s$K"
}

cmd_exec() {
  local K="$1"; shift; check_k "$K"
  local H; H=$(holder_pid "$K") || die "stack s$K is not running"
  [[ $# -gt 0 ]] || die "exec needs a command"
  # Env reaches the inner shell through a file in the stack's private /tmp
  # (sudo would strip it; the password must not appear in any command line).
  local envf="$ROOT/s$K/tmp/.exec_env.$$"
  ( umask 077
    export SAR_STACK_ID="$K" SAR_RADIO_CPU="${RADIO_CPUS[$((K - 1))]}" \
           SAR_RESERVED_CPUS="$(reserved_cpus)" GZ_PARTITION="sar_s$K" \
           SAR_PARALLEL_STACKS="$(ip netns list | grep -c '^sar[1-9]')"
    export -p > "$envf" )
  local cmd="$*"
  sudo_ nsenter -t "$H" -n -m -p -- setpriv --reuid="$ME_UID" --regid="$ME_GID" --init-groups -- \
    bash -c 'f=/tmp/$(basename "$1"); set -a; . "$f"; set +a; rm -f "$f"; cd "$2" && eval "$3"' \
    _ "$envf" "$RUN_DIR" "$cmd"
}

cmd_down() {
  local K="$1"; check_k "$K"
  local H; H=$(holder_pid "$K") && sudo_ kill -KILL "$H"   # PID 1 gone = whole PID ns killed
  sleep 1
  ns_exists "$K" && sudo_ ip netns del "sar$K"
  echo "stack s$K down"
}

cmd_status() {
  local k H
  for k in $(seq 1 9); do
    ns_exists "$k" || continue
    if H=$(holder_pid "$k"); then
      local n; n=$(sudo_ ip netns pids "sar$k" | wc -l)
      echo "s$k: up (pid1 host pid $H, $n processes, radio CPU ${RADIO_CPUS[$((k - 1))]:-?})"
    else
      echo "s$k: netns exists but no PID 1 (stale: stackctl.sh down $k)"
    fi
  done
  host_stack_running && echo "host: a NON-namespaced stack is running"
  return 0
}

case "${1:-}" in
  up) cmd_up "${2:-}" ;;
  exec) shift; cmd_exec "$@" ;;
  down) cmd_down "${2:-}" ;;
  status) cmd_status ;;
  *) sed -n 2,22p "$0"; exit 1 ;;
esac
