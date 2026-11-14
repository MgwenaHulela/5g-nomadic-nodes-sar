#!/usr/bin/env bash
# stop_host_stack.sh — stop a stack that runs on the HOST (started by
# start_full_stack.sh outside stackctl.sh), and only that one: processes in a
# namespaced stack (upgrade 6) are left alone. A plain `pkill -f` from the
# host would see into every stack's PID namespace and kill those too.
# Leaves the host's systemd Open5GS and mongod running.
set -uo pipefail
sudo_() { echo "${SAR_SUDO_PASS:-}" | sudo -S -p '' "$@"; }
HOSTNS=$(readlink /proc/1/ns/pid 2>/dev/null || sudo_ readlink /proc/1/ns/pid)
PATTERNS=(
  "auto_patrol.py" "fast_radio_sampler.py" "video_streams.py" "sensor_streams.py"
  "scripts/sensors/" "adaptive_uplink_cap.py" "channel_bridge.py" "gazebo_viz.py"
  "kinematic_ground.py" "rt_service.py" "uav_px4.py" "log_janitor.sh"
  "px4_sitl_default/bin/px4" "nr-uesoftmodem" "nr-softmodem" "iperf3"
  "gz sim -r -s"
)
n=0
for pat in "${PATTERNS[@]}"; do
  for p in $(pgrep -f -- "$pat" 2>/dev/null); do
    [[ "$p" == "$$" || "$p" == "$PPID" ]] && continue
    [[ "$(sudo_ readlink /proc/$p/ns/pid 2>/dev/null)" == "$HOSTNS" ]] || continue
    sudo_ kill -9 "$p" 2>/dev/null && n=$((n + 1))
  done
done
sleep 1
# Host-side leftovers of that stack: robot netns, F1 netem on host lo.
for r in alpha bravo charlie delta; do
  ip netns list | grep -qw "robot_$r" && sudo_ ip netns del "robot_$r"
done
sudo_ tc qdisc del dev lo root 2>/dev/null
echo "stop_host_stack: killed $n host-namespace processes; namespaced stacks untouched"
