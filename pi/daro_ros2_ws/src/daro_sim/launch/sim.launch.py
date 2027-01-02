#!/usr/bin/env python3
"""
sim.launch.py — Gazebo Harmonic simulation for DARO (no physical hardware needed).

What runs:
  - Gazebo with test_world.sdf (boxes, walls, pillar)
  - daro.sdf robot spawned at origin (physics and simulated LiDAR)
  - sim_esp32: stands in for the ESP32 (motors, encoders, command timeout)
  - The real drive_mode, twist_to_drv, enc_json and wheel_odom nodes, with their normal settings
  - slam_core: robot_state_publisher, base_link→laser TF, SLAM Toolbox

Usage:
  ros2 launch daro_sim sim.launch.py
  ros2 launch daro_sim sim.launch.py rviz:=true
  ros2 launch daro_sim sim.launch.py slam:=false   # then start nav2_stack.launch.py

Drive with Xbox controller (same as real robot):
  Left stick Y = forward/back, Right stick X = turn

View on macOS Docker:
  rviz2 -d <path>/daro_bringup/rviz/slam.rviz
"""
import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

from launch_ros.actions import Node


def generate_launch_description():

    sim_share   = get_package_share_directory("daro_sim")
    slam_share  = get_package_share_directory("daro_slam")
    description = get_package_share_directory("daro_description")
    bringup     = get_package_share_directory("daro_bringup")

    world_file  = os.path.join(sim_share,   "worlds", "test_world.sdf")
    robot_sdf   = os.path.join(description, "urdf",   "daro.sdf")
    bridge_yaml = os.path.join(sim_share,   "config", "gz_bridge.yaml")
    rviz_cfg    = os.path.join(bringup,     "rviz",   "slam.rviz")

    use_rviz  = LaunchConfiguration("rviz")
    log_level = LaunchConfiguration("log_level")

    # ── 1. Gazebo world ───────────────────────────────────────────────────────
    # -s = server only (no GUI), --headless-rendering = EGL software rendering
    # DISPLAY= forces EGL path so ogre2 works without X/GPU for sensor rendering
    # Run GUI separately with: gz sim -g
    gazebo = ExecuteProcess(
        cmd=["gz", "sim", world_file, "-r", "-s", "--headless-rendering", "-v", "4"],
        output="screen",
        additional_env={"DISPLAY": ""},
    )

    # ── 2. Spawn DARO into the world ──────────────────────────────────────────
    spawn_robot = Node(
        package="ros_gz_sim",
        executable="create",
        name="spawn_daro",
        output="screen",
        arguments=[
            "-file", robot_sdf,
            "-name", "daro",
            "-x", "0.0",
            "-y", "0.0",
            "-z", "0.001",
        ],
    )

    # ── 3. Gazebo <-> ROS2 topic bridge ───────────────────────────────────────
    gz_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        name="gz_bridge",
        output="screen",
        parameters=[{"config_file": bridge_yaml}],
    )

    # ── 4. Drive chain: the same nodes and settings as the real robot ─────────
    # /cmd_vel_joy or /cmd_vel_nav -> drive_mode
    # /cmd_vel -> twist_to_drv -> sim_esp32 -> Gazebo -> sim_esp32 -> enc_json
    #          -> wheel_odom -> /odom
    sim_time = {"use_sim_time": True}
    cfg = os.path.join(bringup, "config")
    drive_chain = [
        Node(package="daro_sim", executable="sim_esp32", name="sim_esp32",
             output="screen", parameters=[sim_time]),
        Node(package="daro_actuation", executable="drive_mode",
             name="drive_mode", output="screen",
             parameters=[os.path.join(cfg, "drive_mode.yaml"), sim_time]),
        Node(package="daro_actuation", executable="twist_to_drv",
             name="twist_to_drv", output="screen",
             parameters=[os.path.join(cfg, "twist_to_drv.yaml"), sim_time]),
        Node(package="daro_sensors", executable="enc_json",
             name="enc_json_node", output="screen",
             parameters=[os.path.join(cfg, "daro.yaml"), sim_time]),
        # No EKF in simulation, so wheel odometry provides /odom and its TF.
        Node(package="daro_sensors", executable="wheel_odom",
             name="wheel_odom_node", output="screen",
             parameters=[os.path.join(cfg, "wheel_odom.yaml"), sim_time,
                         {"publish_tf": True, "odom_topic": "/odom"}]),
    ]

    # ── 5. SLAM core: RSP, static TF, SLAM Toolbox ───────────────────────────
    # wheel_odom publishes odom→base_link, so we don't need the static identity
    # TF (publish_odom_tf:=false).
    include_slam_core = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(slam_share, "launch", "slam_core.launch.py")
        ),
        launch_arguments={
            "use_sim_time":    "true",
            "publish_odom_tf": "false",
            "start_slam_toolbox": LaunchConfiguration("slam"),
            "log_level":       log_level,
        }.items(),
    )

    # ── 6. Optional RViz ──────────────────────────────────────────────────────
    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="screen",
        arguments=["-d", rviz_cfg],
        parameters=[{"use_sim_time": True}],
        condition=IfCondition(use_rviz),
    )

    return LaunchDescription([

        DeclareLaunchArgument("log_level", default_value="info"),
        DeclareLaunchArgument("rviz",      default_value="false",
                              description="Launch RViz2 locally"),
        DeclareLaunchArgument("slam",      default_value="true",
                              description="Build a map. Set false to run Nav2 on a saved map"),

        # Gazebo world first
        gazebo,

        # Spawn robot once Gazebo is up
        TimerAction(period=3.0, actions=[spawn_robot]),

        # Bridge + SLAM stack after robot is spawned (needs Gazebo topics)
        TimerAction(period=5.0, actions=[
            gz_bridge,
            *drive_chain,
            include_slam_core,
            rviz_node,
        ]),
    ])
