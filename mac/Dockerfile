# DARO simulation on macOS: Gazebo Harmonic + RViz2, viewed in a browser (noVNC).
FROM osrf/ros:jazzy-desktop

RUN apt-get update && apt-get install -y --no-install-recommends \
      ros-jazzy-ros-gz-sim ros-jazzy-ros-gz-bridge \
      ros-jazzy-slam-toolbox ros-jazzy-teleop-twist-keyboard \
      tigervnc-standalone-server novnc websockify openbox xterm \
      libgl1-mesa-dri libegl1 \
  && rm -rf /var/lib/apt/lists/*

# Nav2, only the parts daro_nav uses. A separate layer, so adding it does not rebuild the rest.
# The fast* packages are listed so they get updated too: Nav2 built against a newer fastcdr
# crashes on its first message ("undefined symbol: eprosima::fastcdr...").
RUN apt-get update && apt-get install -y --no-install-recommends \
      ros-jazzy-nav2-amcl ros-jazzy-nav2-map-server ros-jazzy-nav2-controller \
      ros-jazzy-nav2-planner ros-jazzy-nav2-smoother ros-jazzy-nav2-behaviors \
      ros-jazzy-nav2-bt-navigator ros-jazzy-nav2-velocity-smoother \
      ros-jazzy-nav2-lifecycle-manager ros-jazzy-nav2-navfn-planner \
      ros-jazzy-nav2-dwb-controller \
      ros-jazzy-fastcdr ros-jazzy-fastrtps ros-jazzy-rmw-fastrtps-cpp \
      ros-jazzy-rmw-fastrtps-shared-cpp ros-jazzy-rosidl-typesupport-fastrtps-cpp \
      ros-jazzy-rosidl-typesupport-fastrtps-c \
  && rm -rf /var/lib/apt/lists/*

# start_sim.sh and sim.rviz are mounted by docker-compose.yml
CMD ["/mac/start_sim.sh"]
