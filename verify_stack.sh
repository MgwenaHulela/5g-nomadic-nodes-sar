#!/usr/bin/env bash
#
# verify_stack.sh — read-only verification of the running stack.
# Does NOT start, stop, or restart anything.
#
# Works at both points it is used:
#   * inside restart_ran.sh, before the robots are moved into their network
#     namespaces (every oaitun_* is still in the root namespace), and
#   * standalone after start_full_stack.sh, when each robot's TUN lives in
#     its own namespace (robot_<name>, see scripts/robots.env).
# For each robot in SAR_ROBOTS it finds the TUN in whichever namespace holds
# it, checks the core-assigned address and pings over the air. It also checks
# the gNB and UE processes and, when the channel bridge is running, that it is
# writing fresh rows (a run with ploss never applied is void).
#
# Usage: ./verify_stack.sh        (namespace checks need SAR_SUDO_PASS or
#                                  passwordless sudo)
#
# Exits non-zero (with a FATAL message) at the first hard failure.
#
set -uo pipefail

SELF_DIR="$(cd "$(dirname "$0")" && pwd)"
source "$SELF_DIR/scripts/robots.env"
GNB_LOG=/tmp/gnb.log
CORE_GW=10.45.0.1
BRIDGE_CSV="$SELF_DIR/logs/channel_bridge_log.csv"

die()  { echo "FATAL: $1"; exit 1; }
warn() { echo "  WARNING: $1"; }
asroot() {
  if [[ -n "${SAR_SUDO_PASS:-}" ]]; then
    echo "$SAR_SUDO_PASS" | sudo -S -p '' "$@"
  else
    sudo -n "$@"
  fi
}

echo "== Processes =="
# Match each gNB launch by its config: under the CU/DU split a DU whose CU
# died is still an nr-softmodem process, but the cell is dead.
gnb_up() { pgrep -f "nr-softmodem.*$1" >/dev/null 2>&1; }
if gnb_up gnb.sa.band78.rfsim.conf; then
  echo "  gNB layout: mono"
elif gnb_up gnb-cu.f1.conf || gnb_up gnb-du.f1.rfsim.conf; then
  gnb_up gnb-cu.f1.conf || die "CU/DU split: CU not running (DU alone cannot serve) — check /tmp/gnb_cu.log"
  gnb_up gnb-du.f1.rfsim.conf || die "CU/DU split: DU not running — check /tmp/gnb.log"
  f1=$(awk '{print $1}' /tmp/sar_f1_delay 2>/dev/null)
  echo "  gNB layout: cudu (CU + DU up, F1 delay ${f1:-0} ms one-way)"
else
  die "gNB (nr-softmodem) not running"
fi
# Each OAI modem shows up as a fork pair, hence /2.
UE_PROCS=$(( $(pgrep -c -f nr-uesoftmodem || true) / 2 ))
echo "  gNB running, $UE_PROCS UE(s) for $ROBOT_COUNT robot(s)"
[[ "$UE_PROCS" -ge "$ROBOT_COUNT" ]] || die "only $UE_PROCS UE modem(s) for $ROBOT_COUNT robots"
if ! pgrep -f "gz sim" >/dev/null 2>&1; then
  warn "no Gazebo server found — the bridge will have no poses"
fi

echo "== Robots (TUN, address, over-air ping to core $CORE_GW) =="
FIRST_IP=""
for r in "${ROBOT_NAMES[@]}"; do
  tun=${ROBOT_TUN[$r]}; ns=${ROBOT_NS[$r]}; want=${ROBOT_UE_IP[$r]}
  if ip addr show "$tun" >/dev/null 2>&1; then
    where=root
    ip_now=$(ip -4 addr show "$tun" | grep -oP 'inet \K[\d.]+')
  elif ip netns list 2>/dev/null | grep -qw "$ns"; then
    where=$ns
    ip_now=$(asroot ip netns exec "$ns" ip -4 addr show "$tun" 2>/dev/null | grep -oP 'inet \K[\d.]+') \
      || die "$r: $tun not found in root namespace or in $ns (or sudo failed)"
  else
    die "$r: $tun missing and no namespace $ns — stack not up? Run start_full_stack.sh"
  fi
  [[ -n "$ip_now" ]] || die "$r: $tun has no IPv4 address — PDU session incomplete?"
  [[ "$ip_now" == "$want" ]] || warn "$r: $tun has $ip_now, robots.env expects $want (attach order?)"

  if [[ "$where" == root ]]; then
    # Root namespace: restart_ran.sh's policy routing sends UE-sourced
    # traffic over the air; ping the first robot from each other one.
    if [[ -z "$FIRST_IP" ]]; then
      FIRST_IP=$ip_now; result="(reference)"
    else
      ping -I "$ip_now" -c 2 -W 2 "$FIRST_IP" >/dev/null 2>&1 \
        || die "$r: ping $ip_now -> $FIRST_IP failed — check RRC/RLC state, not just TUN presence"
      result="ping OK"
    fi
  else
    asroot ip netns exec "$ns" ping -c 2 -W 2 "$CORE_GW" >/dev/null 2>&1 \
      || die "$r: ping $CORE_GW from $ns failed — check RRC/RLC state, not just TUN presence"
    result="ping OK"
  fi
  printf '  %-8s %-13s %-14s ns=%-14s %s\n' "$r" "$tun" "$ip_now" "$where" "$result"
done
echo "  connectivity OK"

if pgrep -f channel_bridge.py >/dev/null 2>&1; then
  echo "== Channel bridge =="
  [[ -s "$BRIDGE_CSV" ]] || die "bridge running but $BRIDGE_CSV is empty — no poses yet, or telnet to OAI failed (see /tmp/ch_bridge.log)"
  age=$(( $(date +%s) - $(stat -c %Y "$BRIDGE_CSV") ))
  [[ "$age" -le 10 ]] || die "bridge CSV last written ${age}s ago — bridge stalled"
  if grep -q "connect failed" /tmp/ch_bridge.log 2>/dev/null; then
    warn "telnet connect failures in /tmp/ch_bridge.log — is libtelnetsrv built?"
  fi
  echo "  bridge writing rows (last ${age}s ago)"
fi

RNTIS=$(grep -oP "UE \K[0-9a-f]{4}" "$GNB_LOG" 2>/dev/null | sort -u | tr '\n' ' ')
if [[ -z "$RNTIS" ]]; then
  warn "no RNTIs found in $GNB_LOG — gNB log may have rotated or UEs never attached at MAC layer"
else
  echo "  RNTIs seen in gNB log: $RNTIS"
fi
echo "== Stack OK =="
