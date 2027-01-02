#!/usr/bin/env bash
# Show the map DARO is building live in RViz, in the browser. Start mapping on the Pi first.
# Ctrl-C closes the view; the mapping keeps running on the Pi.
set -euo pipefail
cd "$(dirname "$0")"
PI="${DARO_PI:-DaroPi.local}"

docker compose stop sim >/dev/null 2>&1 || true
docker compose up -d live
trap 'echo "Closing the map view..."; docker compose stop live >/dev/null 2>&1' EXIT

echo "Live map: http://127.0.0.1:6080/vnc.html?autoconnect=true&resize=scale"
ssh -T -o RemoteCommand=none -o RequestTTY=no -o BatchMode=yes -o ConnectTimeout=8 \
    -o ServerAliveInterval=3 -o ServerAliveCountMax=5 "$PI" \
    'source /opt/ros/jazzy/setup.bash; export RMW_IMPLEMENTATION=rmw_fastrtps_cpp; unset ROS_DOMAIN_ID ROS_STATIC_PEERS; exec python3 -u -' \
    < live_map_pi.py \
  | docker exec -i daro_live bash -c 'source /opt/ros/jazzy/setup.bash; exec python3 -u /mac/live_map_view.py'
