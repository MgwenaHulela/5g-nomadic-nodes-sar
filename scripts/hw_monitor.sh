#!/usr/bin/env bash
# hw_monitor.sh — log CPU/board temperatures, CPU frequency, load and memory
# every 10 s, synced to disk at once, so a hard crash leaves its last seconds
# on disk (25 Nov 2026: three crashes under the 2-stack load left no trace).
#
#   setsid nohup scripts/hw_monitor.sh > /dev/null 2>&1 < /dev/null &
#   logs: ~/sar_hwlog/hw_<boot date>.csv   (stop: pkill -f hw_monitor.sh)
set -u
D="$HOME/sar_hwlog"; mkdir -p "$D"
F="$D/hw_$(date +%Y%m%d_%H%M%S).csv"
hw() { for h in /sys/class/hwmon/hwmon*; do [[ "$(cat $h/name 2>/dev/null)" == "$1" ]] && { echo "$h"; return; }; done; }
CT=$(hw coretemp); GB=$(hw gigabyte_wmi); NV=$(hw nvme)
hdr="time,load1,mem_avail_mb,cpu_mhz_max,cpu_mhz_mean,core_max_c,pkg_c"
for i in 1 2 3 4 5 6; do hdr+=",board$i"_c; done
echo "$hdr,nvme_c" > "$F"
while true; do
  read -r l1 _ < /proc/loadavg
  mem=$(awk '/MemAvailable/ {print int($2/1024)}' /proc/meminfo)
  read -r fmax fmean < <(awk '/cpu MHz/ {s+=$4; n++; if ($4>m) m=$4} END {printf "%d %d", m, s/n}' /proc/cpuinfo)
  cmax=0; pkg=""
  for t in "$CT"/temp*_input; do
    v=$(( $(cat "$t") / 1000 )); lab=$(cat "${t%_input}_label" 2>/dev/null)
    [[ "$lab" == Package* ]] && pkg=$v
    (( v > cmax )) && cmax=$v
  done
  row="$(date +%F_%T),$l1,$mem,$fmax,$fmean,$cmax,$pkg"
  for i in 1 2 3 4 5 6; do row+=",$(( $(cat "$GB/temp${i}_input" 2>/dev/null || echo 0) / 1000 ))"; done
  row+=",$(( $(cat "$NV/temp1_input" 2>/dev/null || echo 0) / 1000 ))"
  echo "$row" >> "$F"; sync "$F"
  sleep 10
done
