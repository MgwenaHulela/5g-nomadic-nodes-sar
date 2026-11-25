#!/usr/bin/env bash
#
# restart_ran.sh — clean restart of the OAI RAN (gNB + one UE per robot in
# SAR_ROBOTS) with hard gates at every step. Core network (Open5GS) is left
# untouched.
#
# Usage: ./restart_ran.sh
#        SAR_SPLIT=cudu ./restart_ran.sh   # gNB as CU + DU over F1
#
# SAR_SPLIT selects the gNB layout:
#   mono (default)  one nr-softmodem, gnb.sa.band78.rfsim.conf -> /tmp/gnb.log
#   cudu            CU (gnb-cu.f1.conf, 127.0.0.30) -> /tmp/gnb_cu.log, then
#                   DU (gnb-du.f1.rfsim.conf, 127.0.0.31) -> /tmp/gnb.log.
#                   The DU holds rfsim, channelmod (telnet :9091) and the MAC
#                   stats, so the bridge and every /tmp/gnb.log reader work
#                   unchanged. Configs come from oai_configs/make_cudu_configs.py.
#
# SAR_RADIO_CPU pins the radio thread (ru_thread: rfsim, ~100 % of one core,
# RT priority 97) of the gNB or DU to one CPU, default 2 (the fastest P-core
# on the new PC; 0 takes most housekeeping). Every OAI process — gNB/DU, CU,
# UEs — is started on all OTHER CPUs, so their RT threads (UEthread_0 ~30 %
# each, L1_tx/rx, thread pools) never share the radio core; ru_thread then
# moves itself onto it through --RUs.[0].ru_thread_core. SAR_RADIO_CPU=none
# disables pinning (as on the lab PC).
#
# SAR_CHANNEL selects small-scale fading (channel_bridge.py drives it):
#   awgn (default)  no fading — every run before 2026-11-13.
#   tdl             every link becomes 3GPP TDL-A with SAR_TDL_DS_NS delay
#                   spread (default 100), set by command-line overrides of the
#                   channelmod lists (no config file is edited), and
#                   SAR_RFSIM_REGEN_US (default 1000) makes the patched rfsim
#                   (oai_patches/rfsim_fading_regen.patch) redraw the fading
#                   that often. The bridge sets each link's Rician factor
#                   (LoS/NLoS) and forgetting factor (Doppler) at runtime.
#
# Exits non-zero at the first failed gate rather than continuing blind.
#
set -uo pipefail

OAI_DIR="${OAI_DIR:-$HOME/openairinterface5g}"   # override with OAI_DIR=/path/to/oai
source "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/scripts/robots.env"
CONF_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/oai_configs"
UE_ARGS="-r 106 --numerology 1 --band 78 -C 3319680000 --ssb 516"
SPLIT="${SAR_SPLIT:-mono}"
RADIO_CPU="${SAR_RADIO_CPU:-2}"
CHANNEL="${SAR_CHANNEL:-awgn}"
GNB_CHAN=()
declare -A UE_CHAN_OF=()
case "$CHANNEL" in
  awgn) unset SAR_RFSIM_REGEN_US ;;
  tdl)
    DS_S=$(python3 -c "print(${SAR_TDL_DS_NS:-100}e-9)")
    export SAR_RFSIM_REGEN_US="${SAR_RFSIM_REGEN_US:-1000}"
    # gNB/DU list: 0 = enB0 (unused), 1..4 = ue0..ue3 uplinks
    for i in 0 1 2 3 4; do
      GNB_CHAN+=("--channelmod.modellist_sar.[$i].type" TDL_A
                 "--channelmod.modellist_sar.[$i].ds_tdl" "$DS_S")
    done
    for r in "${ROBOT_NAMES[@]}"; do
      UE_CHAN_OF[$r]="--channelmod.modellist_ue_$r.[0].type TDL_A --channelmod.modellist_ue_$r.[0].ds_tdl $DS_S"
    done
    ;;
  flat)
    # 1-tap Rayleigh/Rician fading (no delay spread): same runtime LoS/NLoS
    # (riceanf) and Doppler (forgetf) control as tdl, ~AWGN's CPU cost.
    # tdl itself segfaults the UE at OAI 09c9bb998f (librfsimulator,
    # rfsimulator_read_beams, also with the redraw off; 14 Nov) and is a
    # 121-tap filter per link at 100 ns, too slow for one radio thread.
    export SAR_RFSIM_REGEN_US="${SAR_RFSIM_REGEN_US:-1000}"
    for i in 0 1 2 3 4; do
      GNB_CHAN+=("--channelmod.modellist_sar.[$i].type" Rayleigh1)
    done
    for r in "${ROBOT_NAMES[@]}"; do
      UE_CHAN_OF[$r]="--channelmod.modellist_ue_$r.[0].type Rayleigh1"
    done
    ;;
  *) echo "ABORT: SAR_CHANNEL must be awgn, flat or tdl (got '$CHANNEL')"; exit 1 ;;
esac
NCPU=$(nproc --all)   # --all: nproc alone counts only CPUs this (possibly pinned) shell may use
if [[ "$RADIO_CPU" == none ]]; then
  OAI_PIN=()
  RU_PIN=()
else
  [[ "$RADIO_CPU" =~ ^[0-9]+$ && "$RADIO_CPU" -lt "$NCPU" ]] || \
    { echo "ABORT: SAR_RADIO_CPU must be none or a CPU number below $NCPU (got '$RADIO_CPU')"; exit 1; }
  # Parallel stacks (SAR_RESERVED_CPUS, see scripts/cpu_pin.env): keep off
  # every stack's radio CPU, not only this one's.
  OTHER_CPUS=$(seq 0 $((NCPU - 1)) | grep -vxF -f <(echo "$RADIO_CPU"; tr ',' '\n' <<< "${SAR_RESERVED_CPUS:-}" | grep .) | paste -sd,)
  OAI_PIN=(taskset -c "$OTHER_CPUS")
  RU_PIN=("--RUs.[0].ru_thread_core" "$RADIO_CPU")
fi
case "$SPLIT" in
  mono) GNB_LAUNCHES=1 ;;
  cudu) GNB_LAUNCHES=2 ;;
  *) echo "ABORT: SAR_SPLIT must be mono or cudu (got '$SPLIT')"; exit 1 ;;
esac

die() { echo "ABORT: $1"; exit 1; }
gate() { echo "  gate: $1"; }

echo "== 1. Kill all OAI, iperf, and bridge processes =="
pkill -9 -f nr-uesoftmodem 2>/dev/null
pkill -9 -f nr-softmodem 2>/dev/null
pkill -9 -f iperf3 2>/dev/null
pkill -9 -f channel_bridge.py 2>/dev/null
sleep 3

N=$(pgrep -c -f "nr-uesoftmodem|nr-softmodem" || true)
[[ "${N:-0}" -eq 0 ]] || die "OAI processes still alive after kill: $(pgrep -af 'nr-')"
gate "no OAI processes running"

echo "== 2. Clean stale TUN interfaces =="
sudo ip link delete oaitun_ue1 2>/dev/null
sudo ip link delete oaitun_ue1p2 2>/dev/null
gate "TUNs cleared"

echo "== 3. Gazebo sanity =="
# count only SERVER instances — the GUI (gz sim -g) attached via
# view_gui.sh is a legitimate second "gz sim" process
GZ_COUNT=$(pgrep -fc "gz sim -r -s" 2>/dev/null || true)   # stack servers only; site viewers run in their own partition
if [[ "${GZ_COUNT:-0}" -eq 0 ]]; then
  echo "  WARNING: no Gazebo running. RAN will start fine, but the bridge will"
  echo "  have no poses. Start it with:"
  echo "    gz sim -r -s ~/sar_sim/worlds/sar_open_field.sdf -v 1 &"
elif [[ "${GZ_COUNT:-0}" -gt 1 ]]; then
  echo "  WARNING: $GZ_COUNT Gazebo instances running — this eats RAM and floods"
  echo "  pose topics. Strongly recommended before continuing:"
  echo "    pkill -9 -f 'gz sim'   # then start exactly ONE instance"
  read -rp "  Continue anyway? [y/N] " ans
  [[ "$ans" == "y" || "$ans" == "Y" ]] || die "fix Gazebo first"
else
  gate "exactly 1 Gazebo instance"
fi

echo "== 4. Start gNB =="
cd "$OAI_DIR" || die "OAI dir not found: $OAI_DIR"
for b in nr-softmodem nr-uesoftmodem; do
  [ -x "cmake_targets/ran_build/build/$b" ] || die "$b not built under $OAI_DIR"
done
echo "  OAI tree: $OAI_DIR ($(git -C "$OAI_DIR" rev-parse --short HEAD 2>/dev/null || echo no-git))"
echo "  gNB layout: $SPLIT, channel: $CHANNEL${SAR_RFSIM_REGEN_US:+ (fading redraw ${SAR_RFSIM_REGEN_US} us)}"
if [[ "$SPLIT" == "mono" ]]; then
  nohup "${OAI_PIN[@]}" ./cmake_targets/ran_build/build/nr-softmodem \
    --rfsim -O "$CONF_DIR/gnb.sa.band78.rfsim.conf" --telnetsrv "${RU_PIN[@]}" "${GNB_CHAN[@]}" \
    > /tmp/gnb.log 2>&1 &
  sleep 10
  pgrep -f nr-softmodem >/dev/null || die "gNB died on startup — check /tmp/gnb.log"
else
  for c in gnb-cu.f1.conf gnb-du.f1.rfsim.conf; do
    [[ -f "$CONF_DIR/$c" ]] || die "$c missing — run oai_configs/make_cudu_configs.py"
  done
  nohup "${OAI_PIN[@]}" ./cmake_targets/ran_build/build/nr-softmodem \
    -O "$CONF_DIR/gnb-cu.f1.conf" --telnetsrv \
    > /tmp/gnb_cu.log 2>&1 &
  sleep 5
  pgrep -f "gnb-cu.f1.conf" >/dev/null || die "CU died on startup — check /tmp/gnb_cu.log"
  gate "CU running"
  nohup "${OAI_PIN[@]}" ./cmake_targets/ran_build/build/nr-softmodem \
    --rfsim -O "$CONF_DIR/gnb-du.f1.rfsim.conf" --telnetsrv "${RU_PIN[@]}" "${GNB_CHAN[@]}" \
    > /tmp/gnb.log 2>&1 &
  for i in $(seq 1 30); do
    sleep 1
    grep -q "Accepting DU" /tmp/gnb_cu.log 2>/dev/null && break
  done
  pgrep -f "gnb-du.f1.rfsim.conf" >/dev/null || die "DU died on startup — check /tmp/gnb.log"
  pgrep -f "gnb-cu.f1.conf" >/dev/null || die "CU died after DU start — check /tmp/gnb_cu.log"
  grep -q "Accepting DU" /tmp/gnb_cu.log || die "no F1 Setup within 30 s — check /tmp/gnb_cu.log and /tmp/gnb.log"
  gate "F1 up (CU accepted DU)"
  sleep 5
fi
ss -ltn | grep -q ":4043 " || die "gNB up but rfsim port 4043 not listening"
gate "gNB running, rfsim listening"
if [[ "$RADIO_CPU" != none ]]; then
  RU_TID=""
  for i in $(seq 1 10); do
    RU_TID=$(ps -eLo tid,comm | awk '$2=="ru_thread"{print $1; exit}')
    [[ -n "$RU_TID" ]] && break
    sleep 1
  done
  [[ -n "$RU_TID" ]] || die "ru_thread not found — cannot confirm radio-core pinning"
  RU_AFF=$(taskset -cp "$RU_TID" 2>/dev/null | awk -F': ' '{print $2}')
  [[ "$RU_AFF" == "$RADIO_CPU" ]] || die "ru_thread affinity is '$RU_AFF', expected CPU $RADIO_CPU"
  gate "radio thread pinned to CPU $RADIO_CPU, other OAI processes on $OTHER_CPUS"
fi

# UEs are started one at a time, each waiting for its own TUN before the
# next begins. Attach order matters: the core assigns 10.45.0.x addresses
# sequentially, and ROBOT_UE_IP in scripts/robots.env assumes that order.
step=5
for r in "${ROBOT_NAMES[@]}"; do
  tun="${ROBOT_TUN[$r]}"; conf="${ROBOT_CONF[$r]}"; log="${ROBOT_LOG[$r]}"
  echo "== $step. Start UE $r =="
  # UE-only RLC buffer cap (oai_patches/rlc_drb_tx_cap.patch, 15 Nov): ~1 s of
  # uplink, as a fielded modem bounds it; 0 = OAI default (10 MB, x5 for AM)
  SAR_RLC_TX_MAXSIZE="${SAR_RLC_TX_MAXSIZE:-300000}" \
  nohup "${OAI_PIN[@]}" ./cmake_targets/ran_build/build/nr-uesoftmodem \
    --telnetsrv --rfsim -O "$CONF_DIR/$conf" $UE_ARGS ${UE_CHAN_OF[$r]:-} \
    > "$log" 2>&1 &
  # wait up to 120s for PDU session (TUN appearing) — rfsim runs at ~2% realtime
  for i in $(seq 1 60); do
    sleep 2
    ip addr show "$tun" >/dev/null 2>&1 && break
    [ $((i % 10)) -eq 0 ] && echo "  still waiting for $r TUN ... (${i}s)"
  done
  ip addr show "$tun" >/dev/null 2>&1 || \
    die "$r TUN ($tun) never appeared — check $log (tail -30)"
  gate "$r attached ($(ip -4 addr show "$tun" | grep -oP 'inet \K[\d.]+'))"
  step=$((step + 1))
done

echo "== 7. Final process-count gate =="
# NOTE: this OAI build forks a companion process per softmodem (observed:
# every launch yields exactly 2 processes with consecutive PIDs). So one
# gNB launch = 2 processes (CU + DU = 4), and N UEs = 2N processes.
GNB_EXPECT=$((GNB_LAUNCHES * 2))
UE_EXPECT=$((ROBOT_COUNT * 2))
GNB_N=$(pgrep -c nr-softmodem)
UE_N=$(pgrep -c nr-uesoftmodem)
[[ "$GNB_N" -eq "$GNB_EXPECT" ]] || \
  die "expected $GNB_EXPECT gNB processes ($GNB_LAUNCHES launch(es) x fork pair), found $GNB_N"
[[ "$UE_N" -eq "$UE_EXPECT" ]] || \
  die "expected $UE_EXPECT UE processes ($ROBOT_COUNT launches x fork pair), found $UE_N"
gate "$GNB_LAUNCHES gNB launch(es) ($SPLIT) + $ROBOT_COUNT UE launches (fork pairs accounted for), no extras"

echo "== 8. Full verification =="
cd ~/sar_sim || die "sar_sim dir not found"
./verify_stack.sh
