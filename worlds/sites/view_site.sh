#!/usr/bin/env bash
# Open a generated real-terrain site in the Gazebo GUI, to look at it.
#   worlds/sites/view_site.sh platteklip
# Runs in its own Gazebo partition, so it never touches a running stack's
# Gazebo (topics, model lists and restart_ran's instance count stay separate).
set -euo pipefail
SITE="${1:?usage: view_site.sh <site name, e.g. platteklip>}"
DIR="$(cd "$(dirname "$0")" && pwd)/$SITE"
WORLD="$DIR/sar_site_$SITE.sdf"
[[ -f "$WORLD" ]] || { echo "no $WORLD — run worlds/sites/make_site.py first"; exit 1; }
export GZ_PARTITION="site_view_$SITE"
export __NV_PRIME_RENDER_OFFLOAD=1 __GLX_VENDOR_LIBRARY_NAME=nvidia
export __EGL_VENDOR_LIBRARY_FILENAMES=/usr/share/glvnd/egl_vendor.d/10_nvidia.json
python3 -c "import json; d=json.load(open('$DIR/site.json')); print(f\"{d['name']}: {d['size_m']:.0f} m square at ({d['lat0']}, {d['lon0']}), ground {d['elev_min_m']:.0f}-{d['elev_max_m']:.0f} m, {d['buildings']} building(s)\")"
echo "Tip: the terrain spans hundreds of metres in height; zoom out (scroll) to see it all."
exec gz sim -v 1 "$WORLD"
