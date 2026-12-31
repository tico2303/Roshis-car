# DARO simulation on macOS: Gazebo Harmonic + RViz2, viewed in a browser (noVNC).
FROM osrf/ros:jazzy-desktop

RUN apt-get update && apt-get install -y --no-install-recommends \
      ros-jazzy-ros-gz-sim ros-jazzy-ros-gz-bridge \
      ros-jazzy-slam-toolbox ros-jazzy-teleop-twist-keyboard \
      tigervnc-standalone-server novnc websockify openbox xterm \
      libgl1-mesa-dri libegl1 \
  && rm -rf /var/lib/apt/lists/*

# start_sim.sh and sim.rviz are mounted by docker-compose.yml
CMD ["/mac/start_sim.sh"]
