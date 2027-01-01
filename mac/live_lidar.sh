#!/usr/bin/env bash
# Show the real car live in RViz, in the browser: LiDAR, body and estimated movement.
# Ctrl-C stops everything.
# Only the LiDAR runs: nothing here can move the wheels, and no map is built.
set -euo pipefail
cd "$(dirname "$0")"
PI="${DARO_PI:-DaroPi.local}"

# The simulator uses the same browser page.
docker compose stop sim >/dev/null 2>&1 || true
docker compose up -d live
trap 'echo "Stopping the live view..."; docker compose stop live >/dev/null 2>&1' EXIT

echo "Live view: http://127.0.0.1:6080/vnc.html?autoconnect=true&resize=scale"
ssh -T -o RemoteCommand=none -o RequestTTY=no -o BatchMode=yes -o ConnectTimeout=8 \
    -o ServerAliveInterval=3 -o ServerAliveCountMax=3 "$PI" \
    'source /opt/ros/jazzy/setup.bash; source ~/Code/ros2_drivers_ws/install/setup.bash; exec python3 -u -' \
    < live_lidar_pi.py \
  | docker exec -i daro_live bash -c 'source /opt/ros/jazzy/setup.bash; exec python3 -u /mac/live_lidar_view.py'
