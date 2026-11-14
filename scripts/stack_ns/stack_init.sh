#!/usr/bin/env bash
# stack_init.sh — PID 1 of one isolated SAR stack (upgrade 6). Run ONLY by
# stackctl.sh, as root, already inside the stack's own network, mount and PID
# namespaces:
#
#   ip netns exec sar<K> unshare --pid --fork --mount-proc stack_init.sh K STATE REPO PX4_DIR
#
# Isolation by namespace, not by renaming: every port, 127.0.0.x address,
# /tmp path, netns name and config file stays exactly as on a single-stack PC,
# so a stack here runs the same software and settings as the runs before it.
#   network  own loopback, ogstun, robot netns, tc qdiscs, gz-transport
#   PID      pgrep/pkill in the stack scripts see only this stack
#   mount    private /tmp, /run/netns, Open5GS + MongoDB data/log dirs, the
#            repo's logs/ (-> logs/stacks/s<K>) and PX4's rootfs
# /etc/open5gs and /etc/mongod.conf are used read-only and never changed.
set -euo pipefail
K="$1"; STATE="$2"; REPO="$3"; PX4_DIR="$4"
say() { echo "[stack s$K] $*"; }

# ── mounts (private to this mount namespace) ────────────────────────────────
mount --make-rprivate /
mkdir -p "$STATE/tmp/.X11-unix"
[[ -d /tmp/.X11-unix ]] && mount --bind /tmp/.X11-unix "$STATE/tmp/.X11-unix"   # GUI viewer
mount --rbind "$STATE/tmp" /tmp
chmod 1777 /tmp
mkdir -p /run/netns && mount -t tmpfs -o mode=755 sar_netns /run/netns
mount --bind "$STATE/open5gs_log" /var/log/open5gs
mount --bind "$STATE/mongo_db" /var/lib/mongodb
mount --bind "$STATE/mongo_log" /var/log/mongodb
mount --bind "$REPO/logs/stacks/s$K" "$REPO/logs"
mount --bind "$STATE/px4_rootfs" "$PX4_DIR/build/px4_sitl_default/rootfs"
say "mounts ready"

# ── network ─────────────────────────────────────────────────────────────────
ip link set lo up
ip link set lo multicast on                       # gz-transport discovery
ip route add 224.0.0.0/4 dev lo 2>/dev/null || true
# Same sysctls the host stack ran with (a fresh netns does not inherit all).
while read -r key val; do sysctl -qw "$key=$val" || true; done < "$STATE/host_sysctls"
# ogstun as systemd-networkd makes it on the host (99-open5gs.netdev/.network),
# owned by open5gs so the unprivileged UPF can attach.
ip tuntap add name ogstun mode tun user open5gs group open5gs
ip addr add 10.45.0.1/16 dev ogstun
ip -6 addr add 2001:db8:cafe::1/48 dev ogstun 2>/dev/null || true
ip link set ogstun up
say "network ready (lo, ogstun 10.45.0.1/16)"

# ── MongoDB (own data dir, same /etc/mongod.conf) ───────────────────────────
setsid setpriv --reuid=mongodb --regid=mongodb --init-groups \
  /usr/bin/mongod --config /etc/mongod.conf > /tmp/mongod.out 2>&1 < /dev/null &
for _ in $(seq 1 60); do
  mongosh --quiet --eval 'db.runCommand({ping:1}).ok' 2>/dev/null | grep -q 1 && break; sleep 1
done
if [[ -d "$STATE/seed/open5gs" && ! -f "$STATE/seed.restored" ]]; then
  mongorestore --quiet --db open5gs "$STATE/seed/open5gs" && touch "$STATE/seed.restored"
fi
SUBS=$(mongosh --quiet open5gs --eval 'db.subscribers.countDocuments()' 2>/dev/null || echo 0)
say "mongod up, $SUBS subscribers"

# ── Open5GS (the host's /etc/open5gs configs, as user open5gs) ──────────────
for svc in nrfd scpd amfd smfd upfd ausfd udmd udrd pcfd nssfd bsfd; do
  setsid setpriv --reuid=open5gs --regid=open5gs --init-groups \
    "/usr/bin/open5gs-$svc" -c "/etc/open5gs/${svc%d}.yaml" > "/tmp/open5gs-$svc.out" 2>&1 < /dev/null &
  [[ "$svc" == nrfd || "$svc" == scpd ]] && sleep 1
done
sleep 3
for svc in nrfd scpd amfd smfd upfd ausfd udmd udrd pcfd nssfd bsfd; do
  pgrep -x "open5gs-$svc" >/dev/null || { say "FATAL: open5gs-$svc died (see /tmp/open5gs-$svc.out)"; exit 1; }
done
say "Open5GS up (11 NFs)"
touch /tmp/stack_ready

# ── PID 1 duty: reap orphans until stackctl.sh down kills us ────────────────
exec python3 -c '
import os, sys, time
sys.argv[0] = "sar_stack_reaper"
while True:
    try:
        os.wait()
    except ChildProcessError:
        time.sleep(1)
' "s$K"
