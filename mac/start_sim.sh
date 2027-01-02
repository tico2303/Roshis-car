#!/usr/bin/env bash
# Builds the DARO packages needed for simulation, then starts a browser-viewable
# desktop: Gazebo (left), RViz2 (right) and a keyboard-drive terminal (bottom).
set -e
source /opt/ros/jazzy/setup.bash

mkdir -p /ws && cd /ws
colcon build --packages-select \
  daro_description daro_bringup daro_slam daro_sim daro_actuation daro_sensors
source install/setup.bash

export DISPLAY=:1
rm -f /tmp/.X1-lock /tmp/.X11-unix/X1
Xvnc :1 -geometry 1600x900 -depth 24 -SecurityTypes None -localhost yes &
until [ -S /tmp/.X11-unix/X1 ]; do sleep 0.2; done

# Fixed window positions
mkdir -p ~/.config/openbox
place() { echo "<application title=\"$1\"><position force=\"yes\"><x>$2</x><y>$3</y></position><size><width>$4</width><height>$5</height></size></application>"; }
{ sed '/<\/applications>/,$d' /etc/xdg/openbox/rc.xml
  place "Gazebo Sim*" 0 0 795 600
  place "*RViz*" 800 0 795 600
  place "Drive*" 0 640 1595 235
  echo '</applications></openbox_config>'
} > ~/.config/openbox/rc.xml
openbox &
websockify --web /usr/share/novnc 6080 localhost:5901 &

(sleep 6; gz sim -g) &
(sleep 8; rviz2 -d /mac/sim.rviz --ros-args -p use_sim_time:=true) &
(sleep 8; xterm -fa Monospace -fs 9 -T "Drive the simulated DARO - click here, then HOLD: i=forward  ,=back  j/l=turn  (release=stop)" \
   -e ros2 run teleop_twist_keyboard teleop_twist_keyboard \
   --ros-args -p speed:=0.2 -p turn:=0.8 -r cmd_vel:=/cmd_vel_joy) &

# slam_core activates SLAM once on a timer; retry in case discovery was slow.
(for _ in $(seq 20); do
   sleep 4
   case "$(ros2 lifecycle get /slam_toolbox 2>/dev/null)" in
     active*)       break ;;
     inactive*)     ros2 lifecycle set /slam_toolbox activate || true ;;
     unconfigured*) sleep 6; ros2 lifecycle set /slam_toolbox configure || true ;;
   esac
 done) &

# Point the Gazebo camera at the robot once the window is ready.
(sleep 16
 gz service -s /gui/follow --reqtype gz.msgs.StringMsg --reptype gz.msgs.Boolean --timeout 5000 --req 'data: "daro"'
 gz service -s /gui/follow/offset --reqtype gz.msgs.Vector3d --reptype gz.msgs.Boolean --timeout 5000 --req 'x: -0.9 y: -0.5 z: 0.7') &

exec ros2 launch daro_sim sim.launch.py rviz:=false
