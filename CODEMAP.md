# Where Things Live

Which file holds which rule. You don't need to read it all: find your question, open the file, and search for the name in the last column.

[LEARNING.md](LEARNING.md) explains *why* things work and [COMMANDS.md](COMMANDS.md) *how to run them*. This page is *where to look*.

*Checked against the code on 1 January 2027. It gives names instead of line numbers, because line numbers move.*

## The pattern to remember

The driving code on the Pi is split into four places. Simpler programs, such as the sensor ones, keep their rules in the `*_node.py` file:

| Place | Holds | Example |
|---|---|---|
| `config/*.yaml` | **The numbers.** Look here first to tune something | How long silence lasts before DARO stops |
| A plain Python file | **The rules** | Who is allowed to drive |
| A `*_node.py` file | **The ROS connections**: what it listens to and sends | Reads `/joy`, sends `/cmd_vel` |
| `launch/*.launch.py` | **What starts together**, with which settings | Everything needed for normal driving |

**The YAML file wins.** Many settings also have a default in the code, but it's only used when the YAML doesn't set one.

All the Pi packages are in `pi/daro_ros2_ws/src/`. The ESP32 code is in `esp32/`.

---

## Safety: what makes DARO stop?

| Rule | File | Look for |
|---|---|---|
| Who may drive, and how you take over | [drive_mode.py](pi/daro_ros2_ws/src/daro_actuation/daro_actuation/drive_mode.py) | `DriveMode`, `on_manual`, `_try_auto` |
| Which buttons, and how long silence means stop | [drive_mode.yaml](pi/daro_ros2_ws/src/daro_bringup/config/drive_mode.yaml) | `stop_button`, `controller_timeout_s` |
| Speed commands stop arriving | [twist_to_drv.yaml](pi/daro_ros2_ws/src/daro_bringup/config/twist_to_drv.yaml) | `cmd_timeout_s` |
| A wheel is stuck, turns the wrong way, or its encoder goes quiet | [wheel_speed_control.py](pi/daro_ros2_ws/src/daro_actuation/daro_actuation/wheel_speed_control.py) | `DiffDriveController`, `_halt`, `stall_timeout_s` |
| The Pi goes quiet (the last line of defence) | [drivebase.cpp](esp32/lib/drive/drivebase.cpp), limit in [drivebase.h](esp32/lib/drive/drivebase.h) | `DriveBase::update`, `timeout_ms` |
| The bumper is pressed | [main.cpp](esp32/src/main.cpp) | `updateBumper`, `STOP_ON_BUMPER` |
| Old commands are thrown away after a reconnect | [ndjson_bridge_node.py](pi/daro_ros2_ws/src/daro_ndjson_bridge/daro_ndjson_bridge/ndjson_bridge_node.py) | `_clear_tx_queue` |

## Act: how DARO moves

| Question | File | Look for |
|---|---|---|
| How fast is full stick? | [teleop_joy.yaml](pi/daro_ros2_ws/src/daro_bringup/config/teleop_joy.yaml) | `scale_linear`, `scale_angular` |
| What are the speed, power and acceleration limits? | [twist_to_drv.yaml](pi/daro_ros2_ws/src/daro_bringup/config/twist_to_drv.yaml) | `max_wheel_rad_s`, `max_duty`, `accel_rad_s2` |
| How does a speed become two wheel speeds? | [wheel_speed_control.py](pi/daro_ros2_ws/src/daro_actuation/daro_actuation/wheel_speed_control.py) | `twist_to_wheel_speeds` |
| How does a wheel hold its speed, or start from rest? | [wheel_speed_control.py](pi/daro_ros2_ws/src/daro_actuation/daro_actuation/wheel_speed_control.py) | `WheelController`, `_feedforward`, `_begin_start` |
| How does it remember that a floor needs more power? | [wheel_speed_control.py](pi/daro_ros2_ws/src/daro_actuation/daro_actuation/wheel_speed_control.py), step size in [twist_to_drv.yaml](pi/daro_ros2_ws/src/daro_bringup/config/twist_to_drv.yaml) | `_extra`, `start_step` |
| How does a wheel change direction? | [wheel_speed_control.py](pi/daro_ros2_ws/src/daro_actuation/daro_actuation/wheel_speed_control.py) | `OPPOSED`, `max_brake_duty` |
| How does power reach the motor? | [motor.cpp](esp32/lib/drive/motor.cpp) | `Motor::apply` |
| Which ESP32 pin is what? | [robot_config.cpp](esp32/lib/core/robot_config.cpp) | `RIGHT_PINS`, `BUMPER_PIN` |

## Talk: the cable between the Pi and ESP32

| Question | File | Look for |
|---|---|---|
| What messages exist? | [protocol.cpp](esp32/lib/protocol/protocol.cpp) | `dispatch`, `onDrv2`, `sendDriveTelemetry` |
| How does the Pi send and receive them? | [ndjson_bridge_node.py](pi/daro_ros2_ws/src/daro_ndjson_bridge/daro_ndjson_bridge/ndjson_bridge_node.py) | `_rx_loop`, `_process_rx_line` |
| When does it reopen a garbled connection? | [link_watch.py](pi/daro_ros2_ws/src/daro_ndjson_bridge/daro_ndjson_bridge/link_watch.py) | `should_reopen` |
| Which port and speed? | [defaults.py](pi/daro_ros2_ws/src/daro_bringup/daro_bringup/defaults.py) | `ESP_PORT`, `BAUD` |

## Sense: what DARO measures

| Question | File | Look for |
|---|---|---|
| How do encoder counts become wheel angles? | [enc_json_node.py](pi/daro_ros2_ws/src/daro_sensors/daro_sensors/enc_json_node.py), settings in [daro.yaml](pi/daro_ros2_ws/src/daro_bringup/config/daro.yaml) | `_build_joint_state`, `ticks_per_rev`, `left_sign` |
| How is the gyro read and scaled? | [bmi160_imu.h](esp32/lib/sensors/imu/bmi160_imu.h) | `GYR_SCALE` |
| How much is the gyro trusted? | [imu_json_node.py](pi/daro_ros2_ws/src/daro_sensors/daro_sensors/imu_json_node.py) | `gyro_var` |
| How are slow sensors kept away from the motors? | [sensor_task.h](esp32/lib/io/sensor_task.h) | `SensorTask` |
| LiDAR port and scan settings | [lidar.yaml](pi/daro_ros2_ws/src/daro_slam/config/lidar.yaml) | `serial_port` |

## Estimate: where DARO thinks it is

| Question | File | Look for |
|---|---|---|
| How do wheel turns become a position? | [wheel_odom_node.py](pi/daro_ros2_ws/src/daro_sensors/daro_sensors/wheel_odom_node.py) | `_integrate_pose` |
| Which sensors are combined, and what for? | [ekf.yaml](pi/daro_ros2_ws/src/daro_slam/config/ekf.yaml) | `odom0_config`, `imu0_config` |
| How is the map built? | [slam.yaml](pi/daro_ros2_ws/src/daro_slam/config/slam.yaml) | `resolution`, `minimum_travel_distance` |
| How does it find itself on a saved map? | [nav2_params.yaml](pi/daro_ros2_ws/src/daro_nav/config/nav2_params.yaml) | `amcl` |
| Where are the wheels and LiDAR on the car? | [daro_min.urdf](pi/daro_ros2_ws/src/daro_description/urdf/daro_min.urdf) | `left_wheel_joint`, `laser_joint` |

## Decide: how DARO picks a route

All in [nav2_params.yaml](pi/daro_ros2_ws/src/daro_nav/config/nav2_params.yaml). Nav2 itself is an installed package, so this repo holds only its settings.

| Question | Look for |
|---|---|
| How big does Nav2 think the car is? | `footprint` |
| How far does it stay from walls? | `inflation_radius` |
| How fast may it drive? | `max_vel_x`, and `max_velocity` under `velocity_smoother` |
| How close counts as "arrived"? | `xy_goal_tolerance` |
| Which planner picks the route? | `planner_server` |

## Start: what runs together

| I'm running… | File |
|---|---|
| Normal driving (starts when the Pi boots) | [start_daro.sh](pi/daro_ros2_ws/start_daro.sh) → [daro.launch.py](pi/daro_ros2_ws/src/daro_bringup/launch/daro.launch.py) |
| Mapping | [slam.launch.py](pi/daro_ros2_ws/src/daro_slam/launch/slam.launch.py) |
| Navigation | [nav.launch.py](pi/daro_ros2_ws/src/daro_nav/launch/nav.launch.py) → [nav2_stack.launch.py](pi/daro_ros2_ws/src/daro_nav/launch/nav2_stack.launch.py) |
| The simulator | [start_sim.sh](mac/start_sim.sh) → [sim.launch.py](pi/daro_ros2_ws/src/daro_sim/launch/sim.launch.py) |
| The ESP32 | [main.cpp](esp32/src/main.cpp): `setup` runs once, then `loop` forever |

## Prove: where the tests are

A test is often the clearest description of a rule. Its name says what should happen.

| Tests | File |
|---|---|
| Who may drive | [test_drive_mode.py](pi/daro_ros2_ws/src/daro_actuation/test/test_drive_mode.py) |
| Wheel speed control | [test_wheel_speed_control.py](pi/daro_ros2_ws/src/daro_actuation/test/test_wheel_speed_control.py) |
| Recovering a garbled cable | [test_link_watch.py](pi/daro_ros2_ws/src/daro_ndjson_bridge/test/test_link_watch.py) |
| Robot measurements match everywhere | [test_model_matches_urdf.py](pi/daro_ros2_ws/src/daro_sim/test/test_model_matches_urdf.py) |
| IMU faults don't freeze the ESP32 | [imu_faults_test.cpp](esp32/test/host/imu_faults_test.cpp) |

---

## Traps

**Change these together.** The same fact is written in more than one place:

| Fact | Places |
|---|---|
| Wheel size and spacing | `daro_min.urdf`, `daro.sdf` (simulator), `wheel_odom.yaml`, `twist_to_drv.yaml`. `test_model_matches_urdf.py` catches a mismatch |
| The car's outline | `footprint` appears twice in `nav2_params.yaml`, once for each costmap |
| Nav2's top speed | `max_vel_x` and `max_velocity` in `nav2_params.yaml` |
| Serial speed | `defaults.py` on the Pi and `SERIAL_BUAD_RATE` (spelled that way) in `robot_config.cpp` |

**These look important but do nothing:**

| Looks like… | The real one |
|---|---|
| `COMMAND_TIMEOUT_MS` in `robot_config.cpp` | `timeout_ms` in `drivebase.h` |
| `BUMPER_ACTIVE_LOW` in `robot_config.cpp` | `updateBumper` in `main.cpp` decides |
| `deadman_button` and `turbo_button` in `daro.yaml` | Nothing uses them. Stop and handover buttons are in `drive_mode.yaml` |
| `cmd_timeout_s`, `thr_max`, `str_max` and `publish_hz` in `manual_drive.launch.py` | Read but never passed on. The wheel settings come from `twist_to_drv.yaml` |
| `drivetrain.cpp` | The old motor code. `main.cpp` uses `drivebase.cpp` and `motor.cpp` |
| `pi/app/` | The system from before ROS. Normal driving doesn't use it |

---

## Finding things yourself

Run these from the project folder.

```bash
git grep -n "cmd_timeout_s"                # every place a name appears
git log --oneline -- pi/daro_ros2_ws/src/daro_actuation      # what changed here, and when
git show 6e1f83b                           # everything one change touched (q to leave)
```

**A good habit:** search for a setting before you change it. If it only appears where it's defined, nothing uses it, which is how the list above was found.
