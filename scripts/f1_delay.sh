#!/usr/bin/env bash
#
# f1_delay.sh — add one-way delay to the F1 link between CU and DU
# (SAR_SPLIT=cudu). Models the UAV (DU) <-> ground (CU) midhaul. The same
# band also carries a single gNB's NG backhaul to the core (mono), so with
# SAR_MIDHAUL=radio both layouts cross the same UAV-to-ground radio.
#
#   scripts/f1_delay.sh set <ms> [jitter_ms]   delay each direction by <ms>
#   scripts/f1_delay.sh clear                  remove it; lo back to noqueue
#   scripts/f1_delay.sh status                 show qdiscs, filters, counters
#
# How: the CU (127.0.0.30) and DU (127.0.0.31) talk over loopback, see
# oai_configs/make_cudu_configs.py. A prio qdisc on lo sends only packets
# between exactly these two addresses (both directions, F1-C SCTP and F1-U
# GTP) to a netem band. Everything else on lo — rfsim IQ samples on :4043,
# NG/N3 to Open5GS, telnet, iperf — goes to plain FIFO bands with a large
# limit, so it is not delayed. The UAV's MAVLink link (PX4 UDP 14600 <->
# ground 14601, SAR_UAV=px4) is delayed too, matched by the ground port: in
# the real system the drone's commands and telemetry share the UAV-to-ground
# midhaul with F1. Check `status` after a run: drops in the FIFO
# bands would mean the qdisc itself disturbed rfsim.
#
# Delay 0 means "clear": runs without F1 delay have no qdisc on lo at all.
# State is written to /tmp/sar_f1_delay for run labelling.
#
# Needs root for tc: SAR_SUDO_PASS or passwordless sudo.
#
set -uo pipefail

MAV_GROUND_PORT=14601
CU_ADDR=127.0.0.30
DU_ADDR=127.0.0.31
MONO_NG_ADDR=127.0.0.1   # oai_configs/gnb.sa.band78.rfsim.conf GNB_IPV4_ADDRESS_FOR_NG_*
AMF_ADDR=127.0.0.5
UPF_ADDR=127.0.0.7
STATE=/tmp/sar_f1_delay
FIFO_LIMIT=100000     # packets; lo default would be txqueuelen (1000)
NETEM_LIMIT=10000

asroot() {
  if [[ -n "${SAR_SUDO_PASS:-}" ]]; then
    echo "$SAR_SUDO_PASS" | sudo -S -p '' "$@"
  else
    sudo -n "$@"
  fi
}
die() { echo "FATAL: $1"; exit 1; }

clear_qdisc() {
  # Only remove a root qdisc this script installed (handle 1: prio).
  if tc qdisc show dev lo | grep -q "qdisc prio 1: root"; then
    asroot tc qdisc del dev lo root || die "could not remove qdisc from lo"
  fi
  echo "0 0" > "$STATE"
}

case "${1:-}" in
  set)
    ms="${2:-}"; jit="${3:-0}"
    [[ "$ms" =~ ^[0-9]+(\.[0-9]+)?$ ]] || die "usage: $0 set <ms> [jitter_ms]"
    [[ "$jit" =~ ^[0-9]+(\.[0-9]+)?$ ]] || die "jitter must be a number of ms"
    root_q=$(tc qdisc show dev lo | grep " root" | head -1)
    if [[ -n "$root_q" && "$root_q" != *noqueue* && "$root_q" != *"prio 1: root"* ]]; then
      die "lo has a root qdisc not made by this script — not touching it: $root_q"
    fi
    clear_qdisc
    if [[ "$ms" == 0 || "$ms" == 0.0 ]]; then
      echo "F1 delay: none (no qdisc on lo)"; exit 0
    fi
    # 4 bands: 1:1-1:3 keep the kernel's default TOS priomap, 1:4 is only
    # reachable through the filters below.
    asroot tc qdisc add dev lo root handle 1: prio bands 4 \
        priomap 1 2 2 2 1 2 0 0 1 1 1 1 1 1 1 1 || die "prio qdisc"
    for b in 1 2 3; do
      asroot tc qdisc add dev lo parent 1:$b handle 1$b: pfifo limit $FIFO_LIMIT || die "fifo band $b"
    done
    if [[ "$jit" == 0 || "$jit" == 0.0 ]]; then
      asroot tc qdisc add dev lo parent 1:4 handle 40: netem delay "${ms}ms" limit $NETEM_LIMIT || die "netem"
    else
      asroot tc qdisc add dev lo parent 1:4 handle 40: netem delay "${ms}ms" "${jit}ms" \
          distribution normal limit $NETEM_LIMIT || die "netem"
    fi
    asroot tc filter add dev lo parent 1: protocol ip prio 1 u32 \
        match ip src $CU_ADDR/32 match ip dst $DU_ADDR/32 flowid 1:4 || die "filter CU->DU"
    asroot tc filter add dev lo parent 1: protocol ip prio 1 u32 \
        match ip src $DU_ADDR/32 match ip dst $CU_ADDR/32 flowid 1:4 || die "filter DU->CU"
    # Single gNB (SAR_SPLIT=mono) with the core on the ground: its NG-C
    # (SCTP to the AMF) and NG-U (GTP to the UPF) cross the same UAV-to-ground
    # radio. The mono gNB uses 127.0.0.1 for NG; nothing else talks between
    # 127.0.0.1 and the AMF/UPF addresses, and in cudu these pairs are idle
    # (the CU uses 127.0.0.30 and sits on the ground with the core).
    for core in $AMF_ADDR $UPF_ADDR; do
      asroot tc filter add dev lo parent 1: protocol ip prio 1 u32 \
          match ip src $MONO_NG_ADDR/32 match ip dst $core/32 flowid 1:4 || die "filter gNB->$core"
      asroot tc filter add dev lo parent 1: protocol ip prio 1 u32 \
          match ip src $core/32 match ip dst $MONO_NG_ADDR/32 flowid 1:4 || die "filter $core->gNB"
    done
    asroot tc filter add dev lo parent 1: protocol ip prio 2 u32 \
        match ip protocol 17 0xff match ip dport $MAV_GROUND_PORT 0xffff flowid 1:4 || die "filter MAVLink up"
    asroot tc filter add dev lo parent 1: protocol ip prio 2 u32 \
        match ip protocol 17 0xff match ip sport $MAV_GROUND_PORT 0xffff flowid 1:4 || die "filter MAVLink down"
    echo "$ms $jit" > "$STATE"
    echo "F1 delay: ${ms} ms one-way (jitter ${jit} ms) between $CU_ADDR and $DU_ADDR, and on UAV MAVLink (udp $MAV_GROUND_PORT)"
    ;;
  clear)
    clear_qdisc
    echo "F1 delay: cleared (lo: $(tc qdisc show dev lo | head -1))"
    ;;
  status)
    echo "state: $(cat "$STATE" 2>/dev/null || echo 'none recorded') (one-way ms, jitter ms)"
    tc -s qdisc show dev lo
    tc filter show dev lo 2>/dev/null
    ;;
  *)
    echo "usage: $0 set <ms> [jitter_ms] | clear | status"; exit 1 ;;
esac
