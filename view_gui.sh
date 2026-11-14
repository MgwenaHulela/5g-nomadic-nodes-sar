#!/usr/bin/env bash
#
# view_gui.sh — attach the Gazebo GUI to the running headless server.
#
# The GUI is a separate process that resolves model:// mesh URIs itself,
# so it needs the same GZ_SIM_RESOURCE_PATH the server got — otherwise the
# x500 and TurtleBots render as empty/wireframe while primitives (ground,
# rocks) look fine.
#
# Rendering: uses the Ogre v1 engine over hardware GLX, which works on this
# machine's NVIDIA GTX 1650 (verified: glxinfo reports NVIDIA GL 4.6, and
# `gz sim -g --render-engine ogre` starts with zero EGL errors). Do NOT
# force LIBGL_ALWAYS_SOFTWARE here: the NVIDIA proprietary driver ignores
# it for its own contexts but it can still route GLX through Mesa/llvmpipe,
# which conflicts with the real NVIDIA X display and yields a blank window
# that then fails. The earlier "libEGL: failed to create dri2 screen" is an
# EGL-path warning specific to the Ogre2 engine; the Ogre v1 engine used
# here goes through GLX and is unaffected.
#
# Usage: ./view_gui.sh   (server must already be up via start_full_stack.sh)
# Upgrade 6: stacks run in their own network namespaces; a viewer started
# outside them sees no Gazebo (14 Nov). Run from the host, this script finds
# the stacks and re-runs itself INSIDE one:
#   ./view_gui.sh        one stack: view it; two: choose
#   ./view_gui.sh 2      view stack 2
if [[ -z "${SAR_STACK_ID:-}" ]] && ip netns list 2>/dev/null | grep -q '^sar[1-9]'; then
  HERE="$(cd "$(dirname "$0")" && pwd)"
  mapfile -t STACKS < <(ip netns list | grep -o '^sar[1-9]' | tr -d sar | sort)
  pick="${1:-}"
  if [[ -z "$pick" && ${#STACKS[@]} -eq 1 ]]; then
    pick="${STACKS[0]}"
  elif [[ -z "$pick" ]]; then
    echo "Running stacks:"
    for k in "${STACKS[@]}"; do
      w=$("$HERE/scripts/stack_ns/stackctl.sh" exec "$k" 'pgrep -af "gz sim -r -[s]" | grep -oE "[a-z0-9_]+\.sdf" | head -1' 2>/dev/null); w="${w%.sdf}"
      echo "  $k) ${w:-no world running}"
    done
    read -r -p "View which stack? [${STACKS[0]}] " pick
    pick="${pick:-${STACKS[0]}}"
  fi
  [[ " ${STACKS[*]} " == *" $pick "* ]] || { echo "no stack '$pick' (running: ${STACKS[*]})"; exit 1; }
  echo "Opening the viewer inside stack $pick ..."
  exec "$HERE/scripts/stack_ns/stackctl.sh" exec "$pick" ./view_gui.sh
fi

set -uo pipefail

SELF_DIR="$(cd "$(dirname "$0")" && pwd)"

PX4_MODELS="$HOME/Desktop/Msc-Research/simulation/PX4-gazebo-models/models"
TB3_MODELS="$HOME/turtlebot3_ws/src/turtlebot3_simulations/turtlebot3_gazebo/models"
TB3_DESC="$HOME/turtlebot3_ws/src/turtlebot3/turtlebot3_description"
export GZ_SIM_RESOURCE_PATH="${SELF_DIR}/models:${SELF_DIR}/models_fuel:${PX4_MODELS}:${TB3_MODELS}:${TB3_DESC}:${GZ_SIM_RESOURCE_PATH:-}"

# Let the GUI find the compiled SarMetricsTable metrics-panel plugin
# (libSarMetricsTable.so lives in build/ after cmake --build). Without this
# the config's <plugin filename="SarMetricsTable"> silently fails to load.
export GZ_GUI_PLUGIN_PATH="${SELF_DIR}/build:${GZ_GUI_PLUGIN_PATH:-}"

pgrep -f "gz sim -r -s" >/dev/null 2>&1 || \
  echo "WARNING: no gz sim server detected — run ./start_full_stack.sh first"

# --render-engine ogre makes the working GLX engine explicit (also set in
# the GUI config), overriding any ogre2/EGL default.
# Render on the NVIDIA GPU: the Intel iGPU (0x7d67) is not supported by
# Ubuntu 22.04's Mesa and gives a blank window (same fix as the server).
export __NV_PRIME_RENDER_OFFLOAD=1 __GLX_VENDOR_LIBRARY_NAME=nvidia
export __EGL_VENDOR_LIBRARY_FILENAMES=/usr/share/glvnd/egl_vendor.d/10_nvidia.json
# PX4 drone models (SAR_UAV=px4) and the generated px4 world copies
export GZ_SIM_RESOURCE_PATH="/tmp/sar_px4/models:$HOME/PX4-Autopilot/Tools/simulation/gz/models:$GZ_SIM_RESOURCE_PATH"
# Real-terrain sites sit hundreds of metres up: lift the saved camera
# (80 80 60) by the ground height at the origin, or it starts inside the hill.
CFG="$SELF_DIR/worlds/sar_patrol_gui.config"
WORLD_NOW=$(pgrep -af "gz sim -r -s" | grep -oE "sar_site_[a-z0-9_]+" | head -1)
if [[ -n "$WORLD_NOW" ]]; then
  GZ0=$(python3 "$SELF_DIR/scripts/site_ground.py" "$WORLD_NOW" 0 0)
  CFG=/tmp/sar_gui_${WORLD_NOW}.config
  awk -v z="$GZ0" '/<camera_pose>/ {printf "  <camera_pose>160 160 %.0f 0 0.5 -2.3</camera_pose>\n", z + 150; next} {print}' \
      "$SELF_DIR/worlds/sar_patrol_gui.config" > "$CFG"
  echo "site $WORLD_NOW: camera lifted to $(awk -v z="$GZ0" 'BEGIN{printf "%.0f", z+150}') m"
fi
exec gz sim -g --render-engine ogre --gui-config "$CFG"
