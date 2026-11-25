#!/usr/bin/env bash
#
# start_full_stack.sh — One-command launcher for the full A2G test stack.
#
# Usage: ./start_full_stack.sh
#
# What it does:
#   1. Verifies prerequisites (MongoDB, Open5GS core)
#   2. Kills stale OAI/Gazebo/bridge/iperf processes
#   3. Starts gNB + UE alpha + UE bravo (via restart_ran.sh)
#   4. Sets up over-air routing + iperf3 servers
#   5. Starts Gazebo (headless) if not already running
#   6. Spawns sar_uav, sar_ground_alpha, sar_ground_bravo
#   7. Starts channel_bridge.py (background)
#   8. Runs a quick verification
#
set -uo pipefail

# sudo password comes from the environment, never the source tree. Export it
# once per shell:  export SAR_SUDO_PASS='...'  (or configure passwordless
# sudo for systemctl/ip/sysctl/iptables/mongosh and leave it unset).
if [[ -z "${SAR_SUDO_PASS:-}" ]] && ! sudo -n true 2>/dev/null; then
  echo "FATAL: set SAR_SUDO_PASS (export SAR_SUDO_PASS='<your sudo password>')"
  echo "       or configure passwordless sudo. It is intentionally not stored in the repo."
  exit 1
fi

# Clean stale Python bytecache
find "$(cd "$(dirname "$0")" && pwd)/scripts" -name "__pycache__" -exec rm -rf {} + 2>/dev/null || true

SELF_DIR="$(cd "$(dirname "$0")" && pwd)"
# OAI tree with the built softmodems; set OAI_DIR to override (exported so
# restart_ran.sh and auto_patrol.py use the same tree).
# Default is the patched tree (16 Nov): after a reboot OAI_DIR was no longer
# exported and the stacks silently fell back to ~/openairinterface5g (no
# file caps, no RLC/fading patches); the radio-thread pin check caught it.
export OAI_DIR="${OAI_DIR:-$HOME/oai_sar}"

# World selector: SAR_WORLD picks the Gazebo world (default open field).
# The generated worlds share their obstacle geometry with channel_bridge.py,
# which reads the same SAR_WORLD to switch its channel model:
#   sar_open_field  flat, probabilistic LoS (no generator)
#   sar_urban       building NLoS            (make_urban_world.py)
#   sar_forest      Weissberger foliage      (make_forest_world.py)
#   sar_hills       knife-edge diffraction   (make_hills_world.py)
#   sar_indoor      enterable building / O2I (make_indoor_world.py)
# If a generated world's SDF is missing, (re)generate it from its module.
WORLD="${SAR_WORLD:-sar_open_field}"
export SAR_WORLD="$WORLD"
source "$SELF_DIR/scripts/robots.env"
source "$SELF_DIR/scripts/cpu_pin.env"
sar_pin_self || exit 1
declare -A WORLD_GEN=(
  [sar_urban]=make_urban_world.py
  [sar_forest]=make_forest_world.py
  [sar_hills]=make_hills_world.py
  [sar_indoor]=make_indoor_world.py
)
if [[ -n "${WORLD_GEN[$WORLD]:-}" && ! -f "$SELF_DIR/worlds/$WORLD.sdf" ]]; then
  python3 "$SELF_DIR/worlds/${WORLD_GEN[$WORLD]}"
fi
CONF_DIR="$SELF_DIR/oai_configs"

die() { echo "FATAL: $1"; exit 1; }
info() { echo "==> $1"; }
ok()   { echo "  OK: $1"; }

# ── 0. Midhaul mode ──────────────────────────────────────────────────────────
# SAR_MIDHAUL=radio: CU + core in a portable ground station, DU on the UAV,
# F1 over a geometry-driven UAV-to-ground radio (scripts/midhaul.py). With
# SAR_SPLIT=mono the whole gNB flies and its NG backhaul crosses that radio.
# Needs a ground-station position; fail before anything starts.
GS_LINE=""
if [[ "${SAR_MIDHAUL:-fixed}" == radio ]]; then
  # cudu: F1 crosses the radio; mono: the single gNB's NG backhaul does.
  GS_LINE=$(cd "$SELF_DIR/scripts" && python3 -c "
import math, sys, midhaul
w = '${SAR_WORLD:-sar_open_field}'
from site_ground import Ground
p = midhaul.gs_position(w, Ground(w))
if p is None: sys.exit(1)
yaw = math.atan2(-p[1], -p[0])          # panel toward the UAV home
print(f'{p[0]:.2f} {p[1]:.2f} {p[2] - midhaul.MAST_M:.2f} {math.sin(yaw / 2):.5f} {math.cos(yaw / 2):.5f}')
") || die "SAR_MIDHAUL=radio: no ground-station position for ${SAR_WORLD:-sar_open_field} (worlds/sites/ground_station.py)"
fi

# A shaper left from the previous start keeps enforcing the LAST link state
# while its bridge is gone: after a battery swap on Platteklip that was 100 %
# loss (drone on the pad, no path to the ground station) and the next start's
# F1 setup timed out (14 Nov). Stop it, and drop its radio qdisc; a FIXED
# delay set by run_f1_sweep.sh before this start is kept.
echo "${SAR_SUDO_PASS:-}" | sudo -S -p '' pkill -f "midhaul_shape[r].py" 2>/dev/null
if [[ "${SAR_MIDHAUL:-fixed}" == radio || "$(awk '{print $1}' /tmp/sar_f1_delay 2>/dev/null)" == radio ]]; then
  bash "$SELF_DIR/scripts/f1_delay.sh" clear >/dev/null 2>&1
  rm -f /tmp/sar_midhaul.json
fi

# ── 1. Prerequisites ──────────────────────────────────────────────────────────

info "Checking prerequisites..."

# Inside a namespaced stack (upgrade 6, scripts/stack_ns/stackctl.sh) the
# stack's own mongod and Open5GS were started by stack_init.sh; systemctl
# would report the HOST's services, so check the processes instead.
if [[ -n "${SAR_STACK_ID:-}" ]]; then
  pgrep -x mongod >/dev/null || die "stack s$SAR_STACK_ID: mongod not running (stackctl.sh down/up $SAR_STACK_ID)"
  for svc in nrfd scpd amfd smfd upfd ausfd udmd udrd pcfd nssfd bsfd; do
    pgrep -x "open5gs-$svc" >/dev/null || die "stack s$SAR_STACK_ID: open5gs-$svc not running (stackctl.sh down/up $SAR_STACK_ID)"
  done
  ok "stack s$SAR_STACK_ID: own mongod + Open5GS (11 NFs) running"
# 1a. MongoDB
elif pgrep -x mongod >/dev/null 2>&1; then
  ok "MongoDB running"
else
  echo "  Starting MongoDB..."
  echo "${SAR_SUDO_PASS:-}" | sudo -S systemctl start mongod 2>/dev/null || \
    die "Could not start MongoDB"
  sleep 2
  ok "MongoDB started"
fi

# 1b. Open5GS core. Stock 2.8.0 routes SBI via the SCP, and registration needs
#     PCF (+ NSSF, BSF), so those must run too: on a PC where the units are
#     not enabled at boot nothing else starts them.
[[ -n "${SAR_STACK_ID:-}" ]] || for svc in nrfd scpd amfd smfd upfd ausfd udmd udrd pcfd nssfd bsfd; do
  if systemctl is-active --quiet "open5gs-${svc}" 2>/dev/null; then
    ok "open5gs-${svc} running"
  else
    echo "  Restarting open5gs-${svc}..."
    echo "${SAR_SUDO_PASS:-}" | sudo -S systemctl restart "open5gs-${svc}" 2>/dev/null || \
      die "Could not restart open5gs-${svc}"
  fi
done
[[ -n "${SAR_STACK_ID:-}" ]] || ok "Open5GS core services running"

# 1c. Subscribers in MongoDB
SUB_COUNT=$(echo "${SAR_SUDO_PASS:-}" | sudo -S mongosh --quiet open5gs --eval 'db.subscribers.countDocuments()' 2>/dev/null)
if [[ "${SUB_COUNT:-0}" -lt 2 ]]; then
  die "Expected at least 2 subscribers in Open5GS, found ${SUB_COUNT:-0}"
fi
ok "Open5GS subscribers: $SUB_COUNT"

# ── 2. Run restart_ran.sh (kills stale procs, starts gNB + alpha + bravo) ─────
info "Starting RAN (gNB + both UEs)..."
cd "$SELF_DIR" || die "Can't cd to $SELF_DIR"
bash restart_ran.sh || die "restart_ran.sh failed"
ok "RAN running"

# ── 3. Setup over-air routing + iperf servers ────────────────────────────────
info "Setting up over-air routing..."
bash scripts/setup_over_air_test.sh setup 2>&1 | grep -v "^$" || \
  die "setup_over_air_test.sh failed"
ok "Routing + iperf servers ready"

# Quick connectivity check
timeout 5 ping -c 1 -I oaitun_ue1 10.0.0.200 >/dev/null 2>&1 || \
  die "Alpha cannot reach 10.0.0.200 over air"
timeout 5 ping -c 1 -I oaitun_ue1p2 10.0.0.201 >/dev/null 2>&1 || \
  die "Bravo cannot reach 10.0.0.201 over air"
ok "Over-air ping OK"

# ── 4. Gazebo ────────────────────────────────────────────────────────────────
info "Starting Gazebo..."

# Model resource paths must be exported on the gz sim SERVER process — the
# server is what resolves model:// URIs when models are spawned later via
# the EntityFactory service. Exporting them only in a spawn script (around
# the gz service client call) does nothing.
PX4_MODELS="$HOME/Desktop/Msc-Research/simulation/PX4-gazebo-models/models"
TB3_MODELS="$HOME/turtlebot3_ws/src/turtlebot3_simulations/turtlebot3_gazebo/models"
TB3_DESC="$HOME/turtlebot3_ws/src/turtlebot3/turtlebot3_description"
[[ -d "$PX4_MODELS" ]] || die "PX4 models dir not found: $PX4_MODELS"
[[ -d "$TB3_MODELS" ]] || die "TurtleBot3 models dir not found: $TB3_MODELS"
# models_fuel: model://<name> aliases so Fuel models find their own textures
# (worlds/g3/fuel_mesh.py make_aliases; without them houses render black).
export GZ_SIM_RESOURCE_PATH="${SELF_DIR}/models:${SELF_DIR}/models_fuel:${PX4_MODELS}:${TB3_MODELS}:${TB3_DESC}:${GZ_SIM_RESOURCE_PATH:-}"

# UAV flight: SAR_UAV=static (default) teleports a static x500 (every run
# before 2026-11-14); SAR_UAV=px4 flies a real x500 under PX4 SITL
# (~/PX4-Autopilot, scripts/uav_px4.py): wind, inertia, battery swaps.
# Gazebo then runs a generated world copy WITHOUT the static sar_uav (PX4
# attaches by name) and with wind (worlds/make_px4_world.py).
UAV_MODE="${SAR_UAV:-static}"
PX4_DIR="${PX4_DIR:-$HOME/PX4-Autopilot}"
WORLD_FILE="$SELF_DIR/worlds/$WORLD.sdf"
# Real-terrain sites (upgrade 5): SAR_WORLD=sar_site_<name> lives in
# worlds/sites/<name>/ (worlds/sites/make_site.py). Heights given to spawns
# below are ABOVE GROUND; gz_z() adds the terrain height (0 on flat worlds).
if [[ "$WORLD" == sar_site_* ]]; then
  WORLD_FILE="$SELF_DIR/worlds/sites/${WORLD#sar_site_}/$WORLD.sdf"
  [[ -f "$WORLD_FILE" ]] || die "no site world $WORLD_FILE — run worlds/sites/make_site.py"
  [[ -d "$SELF_DIR/.sionna_pylib" ]] || die "site worlds need Sionna RT in .sionna_pylib"
fi
# 3GPP worlds (governing table, 14 Nov): SAR_WORLD=sar_g3_<name> lives in
# worlds/g3/<name>/ (worlds/g3/make_world.py); channel from scripts/g3_channel.py.
if [[ "$WORLD" == sar_g3_* ]]; then
  WORLD_FILE="$SELF_DIR/worlds/g3/${WORLD#sar_g3_}/$WORLD.sdf"
  [[ -f "$WORLD_FILE" ]] || die "no 3GPP world $WORLD_FILE — run worlds/g3/make_world.py ${WORLD#sar_g3_}"
fi
gz_z() { python3 "$SELF_DIR/scripts/site_ground.py" "$WORLD" "$1" "$2" \
           | awk -v o="$3" '{printf "%.2f", $1 + o}'; }
export SAR_PX4_HOME_Z="$(gz_z 0 0 0)"
case "$UAV_MODE" in
  static) ;;
  px4)
    [[ -x "$PX4_DIR/build/px4_sitl_default/bin/px4" ]] || die "PX4 not built in $PX4_DIR"
    python3 "$SELF_DIR/worlds/make_px4_world.py" "$WORLD_FILE" /tmp/sar_px4 \
      || die "make_px4_world.py failed"
    WORLD_FILE="/tmp/sar_px4/$WORLD.sdf"
    export GZ_SIM_RESOURCE_PATH="/tmp/sar_px4/models:$PX4_DIR/Tools/simulation/gz/models:$GZ_SIM_RESOURCE_PATH"
    export GZ_SIM_SYSTEM_PLUGIN_PATH="$PX4_DIR/build/px4_sitl_default/src/modules/simulation/gz_plugins${GZ_SIM_SYSTEM_PLUGIN_PATH:+:$GZ_SIM_SYSTEM_PLUGIN_PATH}"
    ;;
  *) die "SAR_UAV must be static or px4 (got '$UAV_MODE')" ;;
esac
# A PX4 left from an earlier start would attach to the new world's drone.
pkill -f "px4_sitl_default/bi[n]/px4" 2>/dev/null && sleep 1

# Always kill any stray/stale gz sim instance first — a manually-started
# instance (wrong flags, wrong world path, or just stale state) would
# otherwise get silently reused, and the rest of this script would think
# it owns a Gazebo it doesn't actually control. Exactly one instance,
# always launched fresh by this script, matching restart_ran.sh's own
# "exactly ONE Gazebo instance" requirement.
# Only the STACK's headless server (gz sim -r -s): a site viewer
# (worlds/sites/view_site.sh, own GZ_PARTITION) or GUI may stay open.
if pgrep -f "gz sim -r -s" >/dev/null 2>&1; then
  echo "  Killing existing Gazebo instance(s)..."
  pkill -9 -f "gz sim -r -s" 2>/dev/null
  sleep 2
fi

# NOTE (2026-10-16): forcing software GL here (LIBGL_ALWAYS_SOFTWARE=1) does
# NOT rescue a broken driver. The worlds load gz-sim-sensors-system with
# ogre2 and sar_burger carries a camera, so even the headless `-s` server
# initialises OGRE. With a usable X display that fails as a GLX BadValue;
# with DISPLAY unset it segfaults inside OGRE resource setup instead. Both
# are fatal, and Mesa cannot help because the X server's GLX extension is
# itself supplied by the mismatched NVIDIA driver. The fix is to repair the
# driver (reboot after the update), not to re-route GL.
#
# NOTE (2026-11-13): on a hybrid-GPU PC (new lab PC: Intel Arrow Lake iGPU,
# PCI ID 0x7d67, + NVIDIA) OGRE picks the Intel GPU, which jammy's Mesa does
# not support ("Driver does not support the 0x7d67 PCI ID"); the server then
# hangs with "SceneBroadcaster: Timed out waiting for state". Route GLX/EGL to
# NVIDIA whenever its driver is present. SAR_GZ_NVIDIA=0 turns this off.
if [[ "${SAR_GZ_NVIDIA:-1}" == "1" ]] && nvidia-smi -L >/dev/null 2>&1 \
   && [[ -f /usr/share/glvnd/egl_vendor.d/10_nvidia.json ]]; then
  export __NV_PRIME_RENDER_OFFLOAD=1
  export __GLX_VENDOR_LIBRARY_NAME=nvidia
  export __EGL_VENDOR_LIBRARY_FILENAMES=/usr/share/glvnd/egl_vendor.d/10_nvidia.json
  ok "Gazebo rendering routed to the NVIDIA GPU"
fi
gz sim -r -s "$WORLD_FILE" -v 1 &>/tmp/gz_sim.log &
GZ_PID=$!
# Every gz CLI call below has a timeout: one stalled call (gz model --list
# after the ground-station spawn, 14 Nov smoke test) otherwise hung the whole
# bring-up until the worker's 15-min limit.
# Heavy worlds (3GPP forest: ~4500 tree models; hilly: 51k-triangle
# terrain) take far longer than 15 s to load; flat worlds still take ~3 s.
for i in $(seq 1 120); do
  sleep 1
  timeout 10 gz topic -l 2>/dev/null | grep -q "/clock" && break
  pgrep -f "gz sim -r -[s]" >/dev/null || break       # died: stop waiting
done
if timeout 10 gz topic -l 2>/dev/null | grep -q "/clock"; then
  ok "Gazebo started (PID $GZ_PID)"
else
  if grep -qE 'X Error|GLX' /tmp/gz_sim.log 2>/dev/null; then
    echo "  HINT: GLX failed. Check 'nvidia-smi' — a driver/library version"
    echo "        mismatch (update without reboot) breaks GL context creation."
    echo "        This script already forces software GL unless SAR_GPU=1."
  fi
  die "Gazebo failed to start — check /tmp/gz_sim.log"
fi

# ── 5. Spawn real robot models (PX4 x500 UAV + TurtleBot3 Burger UGVs) ──────
info "Spawning 3D models..."

# The EntityFactory `name:` field overrides whatever <model name> is inside
# the SDF file, so all three land on pose/info under the sar_* names the
# channel bridge and viz expect (same pattern as worlds/spawn_ground_robot.sh).
# Robots MUST come from the repo-local sar_burger wrapper, not the stock
# TurtleBot3 model. The wrapper adds gz-sim-diff-drive-system, whose cmd_vel
# topic auto-scopes to /model/<name>/cmd_vel — which is how auto_patrol's
# driver moves them. The stock model has no DiffDrive at all, so a robot
# spawned from it appears in the world and publishes poses but can never be
# driven: its cmd_vel topic simply has no subscriber. (alpha/bravo are
# <include>d from model://sar_burger in each world SDF and so were always
# fine; charlie/delta, spawned dynamically here, sat motionless at spawn
# until this was fixed on 2026-10-19.)
UAV_SDF="$SELF_DIR/worlds/x500_static_hold.sdf"
BURGER_SDF="$SELF_DIR/models/sar_burger/model.sdf"
# Ground motion: mountain sites (site.json ground_motion = kinematic) use
# STATIC units moved along the terrain by scripts/kinematic_ground.py
# (rescuers on foot / legged robots); everywhere else wheeled physics.
pkill -f "scripts/kinematic_groun[d].py" 2>/dev/null
GROUND_MOTION=wheeled
if [[ "$WORLD" == sar_site_* ]]; then
  GROUND_MOTION=$(python3 -c "import json; print(json.load(open('$SELF_DIR/worlds/sites/${WORLD#sar_site_}/site.json')).get('ground_motion', 'wheeled'))")
elif [[ "$WORLD" == sar_g3_* && -f "$SELF_DIR/worlds/g3/${WORLD#sar_g3_}/site.json" ]]; then
  GROUND_MOTION=$(python3 -c "import json; print(json.load(open('$SELF_DIR/worlds/g3/${WORLD#sar_g3_}/site.json')).get('ground_motion', 'wheeled'))")
fi
if [[ "$GROUND_MOTION" == kinematic ]]; then
  mkdir -p /tmp/sar_burger_static
  sed '0,/<model name="[^"]*">/s//&\n    <static>true<\/static>/' "$BURGER_SDF" > /tmp/sar_burger_static/model.sdf
  grep -q "<static>true</static>" /tmp/sar_burger_static/model.sdf || die "could not make a static robot model"
  BURGER_SDF=/tmp/sar_burger_static/model.sdf
fi
[[ -f "$UAV_SDF" ]] || die "missing $UAV_SDF"
[[ -f "$BURGER_SDF" ]] || die "missing $BURGER_SDF"

spawn_model() {
  local name="$1" sdf_file="$2" x="$3" y="$4" z="$5"
  if timeout 15 gz model --list 2>/dev/null | grep -q "$name"; then
    echo "  $name already exists"
    return 0
  fi
  timeout 20 gz service -s /world/$WORLD/create \
    --reqtype gz.msgs.EntityFactory \
    --reptype gz.msgs.Boolean \
    --timeout 5000 \
    --req "sdf_filename: \"$sdf_file\", name: \"$name\", pose: {position: {x: $x, y: $y, z: $z}}" \
    >/dev/null 2>&1
  echo "  $name spawned"
}

if [[ "$UAV_MODE" == px4 ]]; then
  # Real x500 on the ground at home; PX4 attaches to it by name, gets its
  # own MAVLink link (14600 -> ground 127.0.0.30:14601, delayed with F1 by
  # scripts/f1_delay.sh), then takes off and holds before the bridge starts.
  # Launch pad on the nearest level spot to home (scripts/launch_pad.py):
  # spawning straight onto a steep home slope tipped the x500 over
  # (Drakensberg, 14 Nov) and PX4 refused to arm. PX4's origin is the pad.
  SPAWNS=""; for r in "${ROBOT_NAMES[@]}"; do read -r sx sy <<< "${ROBOT_SPAWN[$r]}"; SPAWNS+="$sx,$sy "; done
  PAD=$(python3 "$SELF_DIR/scripts/launch_pad.py" "$WORLD" /tmp/sar_px4 "$SPAWNS") || die "no level launch spot"
  read -r padx pady padz <<< "$PAD"
  export SAR_PX4_HOME_Z="$padz"
  spawn_model sar_launch_pad /tmp/sar_px4/launch_pad.sdf "$padx" "$pady" "$padz"
  spawn_model sar_uav /tmp/sar_px4/models/x500_sar/model.sdf "$padx" "$pady" "$(python3 -c "print($padz + 0.25)")"
  echo "  launch pad at ($padx, $pady), top z $padz"
  sleep 2
  ( cd "$PX4_DIR" && PX4_GZ_STANDALONE=1 PX4_SYS_AUTOSTART=4001 PX4_SIM_MODEL=gz_x500 \
      PX4_GZ_MODEL_NAME=sar_uav PX4_GZ_WORLD="$WORLD" \
      setsid nohup ./build/px4_sitl_default/bin/px4 -i 0 -d > /tmp/px4.log 2>&1 < /dev/null & )
  sleep 6
  pgrep -f "px4_sitl_default/bi[n]/px4" >/dev/null || die "PX4 died on start — check /tmp/px4.log"
  ( cd "$PX4_DIR" && ./build/px4_sitl_default/bin/px4-mavlink --instance 0 start \
      -u 14600 -o 14601 -t 127.0.0.30 -m onboard -r 400000 ) >/dev/null \
    || die "could not start PX4's ground MAVLink link"
  timeout 240 python3 "$SELF_DIR/scripts/uav_px4.py" takeoff --alt "${SAR_PX4_ALT:-40}" \
      2>&1 | grep "^\[px4\]" | sed 's/^/  /'
  # Check HEIGHT ABOVE GROUND at home and distance from home. The old check
  # compared PX4's ABSOLUTE z with the altitude, so on any site higher than
  # ~35 m it passed even with the drone tipped over on the slope.
  # The status query reconnects over MAVLink and occasionally returns nothing
  # (a false "takeoff failed" after a good takeoff, 14 Nov): ask up to 3 times.
  POS=""
  for _try in 1 2 3; do
    POS=$(timeout 30 python3 "$SELF_DIR/scripts/uav_px4.py" status 2>/dev/null | grep -oP "pos \(\K[^)]+")
    [[ -n "$POS" ]] && break
    sleep 3
  done
  CHK=$(python3 -c "
x, y, z = (float(v) for v in '$POS'.split(','))
import math
agl = z - $(gz_z 0 0 0); d = math.hypot(x, y)
print(f'{agl:.1f} {d:.1f}', 'OK' if agl > ${SAR_PX4_ALT:-40} - 5 and d < 10 else 'BAD')" 2>/dev/null)
  read -r AGL DHOME VERDICT <<< "$CHK"
  [[ "$VERDICT" == OK ]] || die "PX4 takeoff failed (pos '${POS:-?}', ${AGL:-?} m above home ground, ${DHOME:-?} m from home) — check /tmp/px4.log"
  ok "PX4 x500 airborne ${AGL} m above home ground, ${DHOME} m from home (wind ${SAR_WIND_MS:-5} m/s)"
else
  spawn_model sar_uav "$UAV_SDF" 0 0 "$(gz_z 0 0 40)"
fi
sleep 1
EXPECT_MODELS=(sar_uav)
for r in "${ROBOT_NAMES[@]}"; do
  read -r sx sy <<< "${ROBOT_SPAWN[$r]}"
  spawn_model "sar_ground_$r" "$BURGER_SDF" "$sx" "$sy" "$(gz_z "$sx" "$sy" 0.1)"
  EXPECT_MODELS+=("sar_ground_$r")
  sleep 1
done
if [[ -n "$GS_LINE" ]]; then
  read -r gsx gsy gsz gsqz gsqw <<< "$GS_LINE"
  timeout 20 gz service -s /world/$WORLD/create --reqtype gz.msgs.EntityFactory --reptype gz.msgs.Boolean \
    --timeout 5000 --req "sdf_filename: \"$SELF_DIR/models/sar_ground_station/model.sdf\", name: \"sar_ground_station\", pose: {position: {x: $gsx, y: $gsy, z: $gsz}, orientation: {z: $gsqz, w: $gsqw}}" \
    >/dev/null 2>&1
  EXPECT_MODELS+=(sar_ground_station)
  echo "  sar_ground_station spawned at ($gsx, $gsy) — core$( [[ "${SAR_SPLIT:-mono}" == cudu ]] && echo " + CU here, DU" || echo " here, whole gNB") on the UAV"
fi

# Drivability gate. A robot spawned from an SDF without a DiffDrive plugin
# still appears in `gz model --list` and still publishes poses — it simply
# never moves, because nothing subscribes to its cmd_vel. That is invisible
# in every existing check and shows up only as "this robot's position never
# changes" buried in a finished CSV. Assert a subscriber exists instead.
check_drivable() {
  local missing=()
  for r in "${ROBOT_NAMES[@]}"; do
    local t="/model/sar_ground_$r/cmd_vel"
    local ok=0
    for _try in 1 2 3; do        # the kinematic mover may subscribe a moment later
      timeout 6 gz topic -i -t "$t" 2>/dev/null | grep -q "Subscribers" && { ok=1; break; }
      sleep 2
    done
    [[ $ok -eq 1 ]] || missing+=("sar_ground_$r")
  done
  if [[ ${#missing[@]} -gt 0 ]]; then
    echo "  FATAL: no cmd_vel subscriber for: ${missing[*]}"
    echo "         These robots will appear in the world and publish poses but"
    echo "         will NEVER move. Spawn them from models/sar_burger (which"
    echo "         adds gz-sim-diff-drive-system), not the stock TurtleBot3 SDF."
    return 1
  fi
  echo "  All $ROBOT_COUNT robots drivable (cmd_vel subscriber present)"
  return 0
}

for m in "${EXPECT_MODELS[@]}"; do
  timeout 15 gz model --list 2>/dev/null | grep -q "$m" || \
    die "$m failed to spawn — check /tmp/gz_sim.log"
done
ok "All models spawned"

# Poses take a moment to start flowing after a dynamic spawn; give the
# DiffDrive systems a beat to attach before asserting they are listening.
sleep 2
if [[ "$GROUND_MOTION" == kinematic ]]; then
  setsid nohup python3 "$SELF_DIR/scripts/kinematic_ground.py" --world "$WORLD" \
      --robots "$(IFS=,; echo "${ROBOT_NAMES[*]}")" > /tmp/kinematic_ground.log 2>&1 < /dev/null &
  sleep 3
  pgrep -f "scripts/kinematic_groun[d].py" >/dev/null || die "kinematic ground mover failed — /tmp/kinematic_ground.log"
  ok "Ground units terrain-following (rescuers on foot / legged robots; Tobler speed)"
fi
check_drivable || die "robot spawn produced undrivable models"

# ── 6. Start channel bridge (background) ─────────────────────────────────────
info "Starting channel bridge..."
pkill -f channel_bridge.py 2>/dev/null
sleep 1
mkdir -p "$SELF_DIR/logs"
nohup python3 -u "$SELF_DIR/channel_bridge.py" &>/tmp/ch_bridge.log &
sleep 4
if pgrep -f channel_bridge.py >/dev/null 2>&1; then
  ok "Channel bridge running (logs: /tmp/ch_bridge.log)"
else
  die "Channel bridge failed to start"
fi

# ── 7. Start Gazebo visualisation (background) ──────────────────────────────
info "Starting Gazebo visualisation..."
pkill -f gazebo_viz.py 2>/dev/null
sleep 1
nohup python3 -u "$SELF_DIR/scripts/gazebo_viz.py" &>/tmp/gz_viz.log &
sleep 2
if pgrep -f "gazebo_viz.py" >/dev/null 2>&1; then
  ok "Visualisation running (logs: /tmp/gz_viz.log)"
else
  echo "  WARNING: gazebo_viz.py failed to start"
fi

# Bridge gate: the bridge must be APPLYING path loss, not merely running.
# On 14 Nov a final-test run (open field, cudu 5 ms) passed bring-up with a
# bridge that never wrote a row: ploss stayed 0 (AWGN, no fading) for the
# whole 30 min and the run looked perfect (100 % all-4-up). The old check
# here only printed a NOTE. The bridge can still be in telnet verification
# (up to ~60 s) or waiting for the UAV pose, so give it time, then fail.
bridge_ok=0
for _ in $(seq 1 60); do
  if ! pgrep -f channel_bridge.py >/dev/null 2>&1; then
    echo "  bridge exited:"; tail -8 /tmp/ch_bridge.log | sed 's/^/    /'
    die "channel bridge exited during start-up"
  fi
  if grep -q "ploss" /tmp/ch_bridge.log 2>/dev/null; then bridge_ok=1; break; fi
  sleep 2
done
if [ "$bridge_ok" -ne 1 ]; then
  echo "  bridge never applied path loss:"; tail -8 /tmp/ch_bridge.log | sed 's/^/    /'
  die "channel bridge not applying path loss after 120 s"
fi
ok "Channel bridge applying path loss ($(grep -c ploss /tmp/ch_bridge.log) updates so far)"

# Midhaul radio: the bridge writes /tmp/sar_midhaul.json each tick; the root
# shaper turns it into the F1/MAVLink netem band (delay, rate, loss).
if [[ -n "$GS_LINE" ]]; then
  echo "${SAR_SUDO_PASS:-}" | sudo -S -p '' pkill -f "midhaul_shape[r].py" 2>/dev/null
  echo "${SAR_SUDO_PASS:-}" | sudo -S -p '' env SAR_MH_LATENCY_MS="${SAR_MH_LATENCY_MS:-2.0}" \
      SAR_MH_QUEUE_PKTS="${SAR_MH_QUEUE_PKTS:-500}" \
      setsid nohup python3 "$SELF_DIR/scripts/midhaul_shaper.py" > /tmp/midhaul_shaper.log 2>&1 < /dev/null &
  mh_ok=0
  for _ in $(seq 1 20); do
    tc qdisc show dev lo 2>/dev/null | grep -q "netem 40:.*rate" && { mh_ok=1; break; }
    sleep 1
  done
  [[ "$mh_ok" -eq 1 ]] || { tail -5 /tmp/midhaul_shaper.log; die "midhaul shaper did not apply the radio link"; }
  ok "Midhaul radio applied to F1 + MAVLink: $(tc qdisc show dev lo | grep -o 'netem 40:.*' | cut -c1-90)"
fi

# ── 7b. Log janitor ──────────────────────────────────────────────────────────
# OAI writes ~5GB/h of PHY spam; an unattended overnight run once grew
# /tmp logs to 270GB, filled the disk and crashed the bridge + patrol.
pkill -f "log_janito[r].sh" 2>/dev/null
setsid nohup bash "$SELF_DIR/scripts/log_janitor.sh" &>/tmp/log_janitor.log < /dev/null &
ok "Log janitor running (5GB cap per OAI log)"

# ── 8. Per-robot network namespaces (downlink over-air) ─────────────────────
# Moves each UE TUN into its own netns so the UE IPs stop being local to
# this host. Without this, base->robot traffic (C2 commands, e-stop, ACKs,
# any -R/--reverse test) short-circuits via loopback and never crosses the
# radio. Must run AFTER the UEs attach and AFTER the root-ns connectivity
# checks above (which need the TUNs still in the root namespace).
info "Isolating robot networks (C2/downlink over-air)..."
# `sudo` runs with env_reset, which DROPS SAR_ROBOTS. Without it the script
# falls back to the default four-robot roster, demands a TUN for a robot that
# was never launched (e.g. oaitun_ue1p4 under SAR_ROBOTS=alpha,bravo), dies,
# and leaves EVERY TUN in the root namespace. The stack then looks healthy —
# UEs attached, host pings fine — while the robots have no namespace
# connectivity at all, and the C2 watchdog cannot tell the difference because
# a root-ns TUN still answers a host ping. Pass the roster through explicitly.
NS_OUT=$(echo "${SAR_SUDO_PASS:-}" | sudo -S env SAR_ROBOTS="$SAR_ROBOTS" \
  bash "$SELF_DIR/scripts/setup_robot_netns.sh" setup 2>/dev/null)
echo "$NS_OUT" | sed 's/^/  /'
[[ $(echo "$NS_OUT" | grep -c "downlink OK") -eq "$ROBOT_COUNT" ]] || \
  die "robot netns setup failed — downlink not verified"
ok "Robot namespaces active (uplink + downlink both over air)"

# ── 9. Summary ────────────────────────────────────────────────────────────────
echo ""
echo "══════════════════════════════════════════════════════════════"
echo "  FULL STACK IS UP"
echo "══════════════════════════════════════════════════════════════"
echo ""
echo "  Test connectivity (robots live in netns now):"
echo "    uplink:   sudo ip netns exec robot_alpha ping 10.45.0.1"
echo "    downlink: ping 10.45.0.2        # base -> robot, over air (C2 path)"
echo ""
echo "  Run throughput test:"
echo "    UL: sudo ip netns exec robot_alpha iperf3 -c 10.0.0.200 -t 10"
echo "    UL: sudo ip netns exec robot_bravo iperf3 -c 10.0.0.201 -t 10"
echo ""
echo "  Dynamic A2G (move ground alpha to 150m):"
echo "    gz service -s /world/$WORLD/set_pose \\"
echo "      --reqtype gz.msgs.Pose --reptype gz.msgs.Boolean \\"
echo "      --timeout 2000 \\"
echo "      --req 'name: \"sar_ground_alpha\" position: {x: 150, y: 0, z: 0.1}'"
echo ""
echo "  Channel bridge log:  tail -f /tmp/ch_bridge.log"
echo "  Gazebo log:          tail -f /tmp/gz_sim.log"
echo "  Viz log:             tail -f /tmp/gz_viz.log"
echo "══════════════════════════════════════════════════════════════"
