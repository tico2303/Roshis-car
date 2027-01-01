#!/usr/bin/env bash
# Runs inside the container: a browser-viewable desktop with RViz only.
set -e
source /opt/ros/jazzy/setup.bash
export DISPLAY=:1
rm -f /tmp/.X1-lock /tmp/.X11-unix/X1
Xvnc :1 -geometry 1280x900 -depth 24 -SecurityTypes None -localhost yes &
until [ -S /tmp/.X11-unix/X1 ]; do sleep 0.2; done
mkdir -p ~/.config/openbox
sed 's#</applications>#<application title="*RViz*"><maximized>true</maximized></application></applications>#' \
  /etc/xdg/openbox/rc.xml > ~/.config/openbox/rc.xml
openbox &
websockify --web /usr/share/novnc 6080 localhost:5901 &
ros2 run robot_state_publisher robot_state_publisher /ws/src/daro_description/urdf/daro_min.urdf &
exec rviz2 -d /mac/live.rviz
