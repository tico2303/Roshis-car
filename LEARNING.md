# DARO — Deep Dive: Architecture, Theory & Learnings

> A comprehensive technical reference for the DARO robotics project.
> Written to teach, not just document — every concept is explained from first principles.
>
> **Want to run things yourself?** [COMMANDS.md](COMMANDS.md) has the basic commands for each system.
> **Looking for the code?** [CODEMAP.md](CODEMAP.md) shows which file holds which rule.
>
> Last checked against the code: 1 January 2027. Where this guide and the code disagree, trust the code.

---

## Table of Contents

1. [System Overview](#1-system-overview)
2. [The Three Layers](#2-the-three-layers)
3. [Serial Protocol: How Two Computers Talk](#3-serial-protocol-how-two-computers-talk)
4. [ROS2: The Nervous System](#4-ros2-the-nervous-system)
5. [Topic Map: Every Message Explained](#5-topic-map-every-message-explained)
6. [Motor Control Theory](#6-motor-control-theory)
7. [Closed-Loop Wheel Speed Control](#7-closed-loop-wheel-speed-control)
8. [Sensors & Signal Processing](#8-sensors--signal-processing)
9. [Odometry: Where Am I?](#9-odometry-where-am-i)
10. [Sensor Fusion & the EKF](#10-sensor-fusion--the-ekf)
11. [SLAM: Mapping the Unknown](#11-slam-mapping-the-unknown)
12. [TF Transforms: Frames of Reference](#12-tf-transforms-frames-of-reference)
13. [Navigation with Nav2](#13-navigation-with-nav2)
14. [Simulation with Gazebo](#14-simulation-with-gazebo)
15. [System Configuration & Deployment](#15-system-configuration--deployment)
16. [Debugging Playbook](#16-debugging-playbook)
17. [Glossary](#17-glossary)

---

## 1. System Overview

DARO is a differential-drive robot with three computing layers that work together:

```
┌─────────────────────────────────────────────────────────────────────┐
│                        macOS (Dev Machine)                         │
│  Docker container running ROS2 Jazzy, viewed in a browser          │
│  ├─ Simulator: Gazebo Harmonic + RViz2 (mac/start_sim.sh)          │
│  └─ Live view of the real car (mac/live_lidar.sh, over SSH)        │
└────────────────────────┬────────────────────────────────────────────┘
                         │  ROS2 DDS (DOMAIN_ID=27), or SSH for the live view
                         │
┌────────────────────────┴────────────────────────────────────────────┐
│                     Raspberry Pi (Ubuntu 24)                        │
│  ROS2 Jazzy nodes:                                                  │
│  ├─ ndjson_bridge    (serial ↔ ROS2)                               │
│  ├─ teleop + joy     (Xbox controller → /cmd_vel)                  │
│  ├─ twist_to_drv     (/cmd_vel + encoders → wheel speed control)   │
│  ├─ sensor nodes     (IMU, encoders, ToF → ROS2 messages)          │
│  ├─ wheel_odom       (encoder integration → odometry)              │
│  ├─ EKF              (sensor fusion → filtered odometry)           │
│  ├─ SLAM Toolbox     (LiDAR + odometry → map)    [mapping]         │
│  ├─ AMCL + Nav2      (saved map + goal → /cmd_vel) [navigating]    │
│  └─ sllidar_node     (LiDAR driver → /scan)                       │
└────────────────────────┬────────────────────────────────────────────┘
                         │  USB Serial (COBS-framed NDJSON, 115200 baud)
                         │
┌────────────────────────┴────────────────────────────────────────────┐
│                        ESP32 (Microcontroller)                      │
│  Real-time firmware (Arduino/C++):                                  │
│  ├─ Protocol          (COBS + CRC-16 serial framing)               │
│  ├─ DriveBase         (50Hz motor control loop)                    │
│  ├─ Motor × 2         (DRV8871 H-bridge + quadrature encoder)     │
│  ├─ BMI160 IMU        (6-axis accelerometer + gyroscope)           │
│  ├─ VL53L0X ToF       (time-of-flight distance sensor)            │
│  ├─ Bumper switch     (collision detection)                        │
│  └─ Feeder servo      (pellet dispensing, currently switched off)  │
└─────────────────────────────────────────────────────────────────────┘
```

**Why three layers?**

| Layer | Why it exists |
|-------|---------------|
| **ESP32** | Predictable timing. Dedicated hardware generates the motor PWM and counts every encoder pulse, and the firmware stops the motors by itself if the Pi goes quiet. Linux can pause a program at any moment, so it can't promise this. |
| **Raspberry Pi** | Compute. Runs wheel speed control, sensor fusion, SLAM and planning. Linux gives us networking, ROS2, Python. |
| **macOS** | Development. Visualization (RViz), simulation (Gazebo), code editing. Not on the robot. |

### The Loop Every Autonomous Robot Runs

The layers above show *where* code runs. This shows *what it is for*:

```
SENSE      encoders, IMU, LiDAR            "What do I measure?"      §8
  ↓
ESTIMATE   wheel_odom → EKF → SLAM/AMCL    "Where am I?"             §9–13
  ↓
DECIDE     joystick or Nav2 → /cmd_vel     "How should I move?"      §13
  ↓
ACT        twist_to_drv → bridge → ESP32   "Make the wheels do it"   §6–7
  ↓
  └─ the wheels turn, the sensors change, and it starts again
```

**`/cmd_vel` is the seam.** It says only "go this fast, turn this fast". A person, Nav2 or a keyboard can produce it, and the motor code never needs to know which. When you add a new behavior, it almost always plugs in here.

**Fast loops sit inside slow ones.** Each loop trusts the one below it to do its job, just as you think about the destination while your legs handle balance:

| Loop | Rate | Question it answers |
|------|------|---------------------|
| Global planner (Nav2) | ~1 Hz | Which route reaches the goal? |
| Local controller (Nav2) | 20 Hz | What speed follows the route without hitting anything? |
| Wheel speed control (`twist_to_drv`) | 50 Hz, with new encoder data at 10 Hz | How much power gives that speed? |
| Firmware drive loop (ESP32) | 50 Hz | Is the command still fresh? Apply it. |
| PWM hardware (ESP32) | 20,000 Hz | Motor on or off, right now? |

---

## 2. The Three Layers

### ESP32 Firmware (C++/Arduino)

The ESP32 runs a **superloop** — a pattern where `loop()` runs continuously and checks timing to decide what to do:

```
┌──────────────────────────────────────────────────┐
│                   loop()                          │
│                                                   │
│  ┌─ proto.poll()          ← every byte (always)  │
│  │   Parse serial, dispatch callbacks             │
│  │                                                │
│  ├─ drive.update()        ← every 20ms (50Hz)    │
│  │   Apply motor commands, read encoders          │
│  │                                                │
│  ├─ sendDriveTelemetry()  ← every 100ms (10Hz)   │
│  │   Publish encoder ticks + velocity to Pi       │
│  │                                                │
│  ├─ bumper.update()       ← every cycle           │
│  │   Debounce, detect press, emergency stop       │
│  │                                                │
│  └─ sensorTask.publish()  ← every cycle           │
│      Send readings the sensor task has ready      │
│                                                   │
└───────────────────────▲──────────────────────────┘
                        │ finished readings
┌───────────────────────┴──────────────────────────┐
│   sensor task (the ESP32's other core)            │
│   Read IMU + ToF over I2C, reset them if stuck    │
└──────────────────────────────────────────────────┘
```

**Key concept: Non-blocking design.** Nothing in this loop calls `delay()`. Each subsystem checks `millis()` to see if it's time to run, so no task makes the others wait on purpose.

**The catch:** everything inside the loop shares one thread, so the design only works while every task is short. Sensor reads broke that rule: a stuck one takes a full second. They now run in their own task on the second core (worked example 6 in §16).

**How the two cores share data safely:** each sensor is handed back and forth, like a baton. The sensor task fills in a reading and sets a "ready" flag, then leaves that sensor alone until the loop has sent the reading and cleared the flag. Only one side ever holds it, so neither can see a half-written value and the loop never waits.

### Raspberry Pi (Python/ROS2)

The Pi runs multiple independent **ROS2 nodes** — each is a separate process that communicates through **topics** (named message channels). This is the **publish-subscribe pattern**:

```
                    ┌──────────────┐
                    │   ROS2 DDS   │   ← middleware (handles discovery,
                    │  (Pub/Sub)   │      serialization, transport)
                    └──────┬───────┘
                           │
         ┌─────────────────┼─────────────────┐
         │                 │                 │
    ┌────┴────┐      ┌────┴────┐      ┌────┴────┐
    │ Node A  │      │ Node B  │      │ Node C  │
    │(publishes)     │(sub+pub)│      │(subscribes)
    └─────────┘      └─────────┘      └─────────┘
```

**Why pub/sub?** Any node can publish or subscribe to any topic without knowing who else is listening. You can add a data logger node without changing any existing code. You can swap a real LiDAR for a simulated one — downstream nodes don't know or care.

### Data Flow: Controller to Wheels

Here's what happens when you push the joystick forward:

```
Xbox Controller (Bluetooth)
    │
    ▼
joy_node                     reads /dev/input/js0, publishes Joy msg
    │  /joy
    ▼
teleop_twist_joy             maps stick axes → linear.x / angular.z
    │  /cmd_vel_joy
    ▼
drive_mode_node              passes on the controller or Nav2, never both (§6)
    │  /cmd_vel
    ▼
twist_to_drv_node            wheel speeds from geometry, then power from
    │                        encoder feedback (§7)
    │  /esp32/tx_json         {"type":"drv2","left":-0.24,"right":-0.24}
    ▼
ndjson_bridge_node           COBS-encode + CRC-16 + serial write
    │  USB Serial
    ▼
ESP32: protocol.poll()       COBS-decode + CRC-verify + JSON parse
    │
    ▼
ESP32: handleDrive2()        stores command in DriveBase
    │
    ▼
ESP32: drive.update()        applies PWM to DRV8871 H-bridges
    │
    ▼
Motors spin                  encoders count ticks
    │
    ▼
ESP32: sendDriveTelemetry()  publishes ticks + velocity back to Pi
    │  USB Serial
    ▼
ndjson_bridge_node           publishes to /esp32/rx_json/enc
    │  /esp32/rx_json/enc
    ▼
enc_json_node                converts ticks → JointState (radians)
    │  /wheel/joint_states ──► also back to twist_to_drv_node (feedback)
    ▼
wheel_odom_node              integrates position (dead reckoning)
    │  /wheel/odom
    ▼
EKF (robot_localization)     fuses with IMU yaw rate
    │  /odom
    │  TF: odom → base_link
    ▼
SLAM Toolbox                 matches LiDAR scans to build map
    │  /map
    │  TF: map → odom
    ▼
RViz2                        renders everything
```

Notice the arrow that goes back up, from the encoders to `twist_to_drv`. That one connection turns "send power and hope" into "ask for a speed and check". Section 7 is about it.

(The power values are negative when driving forward because both motors are wired the opposite way round. `twist_to_drv.yaml` corrects for this, so nothing above it has to care.)

---

## 3. Serial Protocol: How Two Computers Talk

The Pi and ESP32 communicate over USB serial at 115200 baud. Raw serial is unreliable — bytes get corrupted, messages get split across reads. DARO uses a layered protocol to handle this:

### Layer 1: COBS Framing

**Problem:** How does the receiver know where one message ends and the next begins?

**Solution: COBS (Consistent Overhead Byte Stuffing).** A technique that guarantees no `0x00` bytes appear in the data, so `0x00` can be used as an unambiguous frame delimiter.

```
Original:   {"type":"enc"}\t1a2b     (may contain 0x00 bytes)
                    │
                    ▼
COBS encode: removes all 0x00s, adds overhead bytes
                    │
                    ▼
On wire:    [COBS encoded bytes] 0x00  ← delimiter, never in data
                    │
                    ▼
COBS decode: receiver reads until 0x00, then reverses the encoding
```

**How COBS works conceptually:**
- Scan the data for zero bytes
- Replace each zero with a "pointer" that says how far ahead the next zero (or end) is
- The first byte is always such a pointer
- Overhead: at most 1 byte per 254 bytes of data (~0.4%)

**Why not just use newlines?** Newlines (`\n`) can appear in corrupted data, inside strings, or from debug prints. A single stray `Serial.println()` in the ESP32 code would corrupt the entire stream. COBS with `0x00` delimiter is binary-safe and unambiguous.

### Layer 2: CRC-16 Checksum

**Problem:** Even with framing, bits can flip during transmission (electrical noise, USB glitches).

**Solution: CRC-16/XMODEM** appended to every message.

```
JSON payload:  {"type":"enc","seq":42}
CRC-16:        computed over the JSON bytes → 0x1A2B
Wire format:   {"type":"enc","seq":42}\t1a2b
                                       ↑ tab separator
```

The receiver:
1. Splits on `\t`
2. Computes CRC-16 of the JSON part
3. Compares with the received hex — if mismatch, silently drops the frame
4. Logs drop statistics every 10 seconds for monitoring

**CRC-16/XMODEM** uses polynomial `0x1021`. It catches:
- All single-bit errors
- All double-bit errors
- All burst errors up to 16 bits
- 99.997% of longer bursts

### Layer 3: JSON Messages

Every message is a JSON object with a `"type"` field:

| Type | Direction | Purpose | Example |
|------|-----------|---------|---------|
| `drv2` | Pi → ESP32 | Differential drive command | `{"type":"drv2","left":0.5,"right":-0.3}` |
| `enc` | ESP32 → Pi | Encoder telemetry | `{"type":"enc","t_ms":1234,"left":{"dt":5,"tot":660,"rad_s":2.1},"right":{...}}` |
| `sens` | ESP32 → Pi | Sensor data (IMU, bumper, etc.) | `{"type":"sens","data":{"sensor":"imu","linear_acceleration":{...},...}}` |
| `boot` | ESP32 → Pi | Startup announcement | `{"type":"boot","uptime_s":0}` |
| `ping`/`pong` | Both | Heartbeat | `{"type":"ping","seq":1}` |
| `err` | ESP32 → Pi | Error/debug message | `{"type":"err","src":"I2C","msg":"begin FAILED"}` |
| `feed` | Pi → ESP32 | Feeder command | `{"type":"feed","cmd":"open","ms":700}` |

---

## 4. ROS2: The Nervous System

### What is ROS2?

ROS2 (Robot Operating System 2) is not an operating system — it's a **middleware framework** for building robot software. It provides:

1. **Pub/Sub messaging** — nodes communicate through typed topics
2. **Service calls** — synchronous request/response
3. **Parameter system** — runtime configuration
4. **TF2** — coordinate frame management
5. **Launch system** — orchestrate multiple nodes
6. **Lifecycle management** — controlled startup/shutdown

### Key Concepts

**Node:** A single-purpose process. Each node does one thing well:
- `ndjson_bridge_node` — only handles serial ↔ ROS2 transport
- `twist_to_drv_node` — only turns a requested speed into motor power
- `wheel_odom_node` — only integrates encoder data into odometry

**Topic:** A named channel with a specific message type. Publishers write to it, subscribers read from it. The middleware handles the plumbing.

**Message:** A structured data type. ROS2 defines standard messages (like `sensor_msgs/LaserScan`) so that any LiDAR driver can publish data that any SLAM algorithm can read — without either knowing about the other.

**QoS (Quality of Service):** Per-topic reliability settings:
- **RELIABLE** — retransmit lost messages (good for commands)
- **BEST_EFFORT** — drop lost messages (good for high-frequency sensor data)

**Launch file:** A Python script that starts multiple nodes with parameters. Equivalent to a Docker Compose file for ROS2 nodes.

### DARO's Node Graph

```
┌─────────────────────────────────────────────────────────────────────────┐
│                           ROS2 Node Graph                               │
│                                                                         │
│  ┌──────────┐    /joy     ┌──────────────────┐  /cmd_vel  ┌──────────┐│
│  │ joy_node ├────────────►│teleop_twist_joy  ├───────────►│twist_to_ ││
│  └──────────┘             └──────────────────┘            │drv_node  ││
│                                                           └────┬─────┘│
│  ┌──────────┐    /joy     ┌──────────────────┐                 │      │
│  │ joy_node ├────────────►│ joy_buttons_node ├──► /daro/events/*      │
│  └──────────┘             └──────────────────┘                 │      │
│                                                                │      │
│                                                    /esp32/tx_json     │
│                                                                │      │
│  ┌─────────────────────────────────────────────────────────────┤      │
│  │              ndjson_bridge_node                              │      │
│  │  ┌──────────────┐    ┌──────────────┐                      │      │
│  │  │  RX thread   │    │  TX queue    │◄─────────────────────┘      │
│  │  │  (serial→ROS)│    │  (ROS→serial)│                             │
│  │  └──────┬───────┘    └──────────────┘                             │
│  └─────────┼─────────────────────────────────────────────────────────┘│
│            │                                                          │
│   ┌────────┼───────────────────────────────────┐                     │
│   │        ├──► /esp32/rx_json/enc             │                     │
│   │        ├──► /esp32/rx_json/sens            │                     │
│   │        ├──► /esp32/rx_json/tof             │                     │
│   │        └──► /esp32/rx_json/all             │                     │
│   └────────────────────────────────────────────┘                     │
│                    │               │                                  │
│                    ▼               ▼                                  │
│  ┌──────────────────┐  ┌──────────────────┐  ┌──────────────────┐   │
│  │  enc_json_node   │  │  imu_json_node   │  │ tof_to_range_node│   │
│  └────────┬─────────┘  └────────┬─────────┘  └────────┬─────────┘   │
│  /wheel/joint_states   /imu/data_raw          /tof/range            │
│           │                     │                                    │
│           ▼                     │                                    │
│  ┌──────────────────┐          │                                    │
│  │  wheel_odom_node │          │                                    │
│  └────────┬─────────┘          │                                    │
│     /wheel/odom                │                                    │
│           │                     │                                    │
│           ▼                     ▼                                    │
│  ┌──────────────────────────────────────┐                           │
│  │         EKF (robot_localization)     │                           │
│  │   Fuses: /wheel/odom + /imu/data_raw│                           │
│  └────────┬─────────────────────────────┘                           │
│    /odom                                                             │
│    TF: odom → base_link                                             │
│           │                                                          │
│           ▼                                                          │
│  ┌──────────────────┐     /scan     ┌──────────────────┐           │
│  │   SLAM Toolbox   │◄─────────────│   sllidar_node   │           │
│  └────────┬─────────┘               └──────────────────┘           │
│      /map │  TF: map → odom                                        │
│           ▼                                                          │
│  ┌──────────────────┐                                               │
│  │      RViz2       │                                               │
│  └──────────────────┘                                               │
└─────────────────────────────────────────────────────────────────────┘
```

Two things this picture leaves out:
- `/wheel/joint_states` also goes to `twist_to_drv_node`, closing the speed loop (§7).
- When navigating, AMCL replaces SLAM Toolbox, and Nav2 drives through `/cmd_vel_nav` (§13).
- `drive_mode_node` sits between `teleop_twist_joy` and `twist_to_drv_node`, and chooses between the controller and Nav2 (§6).

---

## 5. Topic Map: Every Message Explained

### Command Topics (Human or Nav2 → Robot)

| Topic | Type | Hz | Publisher | What it carries |
|-------|------|----|-----------|-----------------|
| `/joy` | `sensor_msgs/Joy` | varies | `joy_node` | Raw controller state: `axes[]` (sticks, triggers), `buttons[]` (A/B/X/Y/etc.) |
| `/cmd_vel_joy` | `geometry_msgs/Twist` | varies | `teleop_twist_joy` | What the person wants |
| `/cmd_vel_nav` | `geometry_msgs/Twist` | 20 | Nav2's `velocity_smoother` | What Nav2 wants |
| `/cmd_vel` | `geometry_msgs/Twist` | 50 | `drive_mode_node` only | The chosen velocity command: `linear.x` (forward m/s), `angular.z` (turn rad/s) |
| `/drive_mode` | `std_msgs/String` | on change | `drive_mode_node` | `manual` or `auto` |
| `/esp32/tx_json` | `std_msgs/String` | 50 | `twist_to_drv_node` | JSON motor power for the ESP32: `{"type":"drv2","left":0.5,"right":-0.3}` |

### Sensor Topics (Robot → World Model)

| Topic | Type | Hz | Publisher | What it carries |
|-------|------|----|-----------|-----------------|
| `/esp32/rx_json/enc` | `std_msgs/String` | 10 | `ndjson_bridge` | Raw encoder JSON from ESP32 |
| `/esp32/rx_json/sens` | `std_msgs/String` | 10 | `ndjson_bridge` | Raw IMU JSON, plus a message when the bumper changes |
| `/esp32/rx_json/tof` | `std_msgs/String` | 10 | `ndjson_bridge` | Raw ToF JSON from ESP32 |
| `/wheel/joint_states` | `sensor_msgs/JointState` | 10 | `enc_json_node` | Wheel positions (radians) and velocities (rad/s). Used for odometry and speed control |
| `/imu/data_raw` | `sensor_msgs/Imu` | 10 | `imu_json_node` | Linear acceleration (m/s²) and angular velocity (rad/s) |
| `/tof/range` | `sensor_msgs/Range` | 10 | `tof_to_range_node` | Distance measurement in meters. Nothing uses it yet |
| `/scan` | `sensor_msgs/LaserScan` | 10 | `sllidar_node` | 360° laser range data (distance per angle) |

### State Estimation Topics

| Topic | Type | Hz | Publisher | What it carries |
|-------|------|----|-----------|-----------------|
| `/wheel/odom` | `nav_msgs/Odometry` | 10 | `wheel_odom_node` | Dead-reckoned position (x, y, θ) from encoders alone |
| `/odom` | `nav_msgs/Odometry` | 20 | `ekf_node` | EKF-fused position combining wheel odom + IMU. The EKF calls this `/odometry/filtered` by default; the launch file renames it to what Nav2 expects |
| `/map` | `nav_msgs/OccupancyGrid` | up to 2 | `slam_toolbox`, or `map_server` when navigating | 2D occupancy grid map (0=free, 100=occupied, -1=unknown) |

### Event Topics

| Topic | Type | Hz | Publisher | What it carries |
|-------|------|----|-----------|-----------------|
| `/daro/events/<name>` | `std_msgs/Empty` | event | `joy_buttons_node` | Button press events (a, b, x, y, lb, rb, etc.). Nothing uses them yet |

---

## 6. Motor Control Theory

### H-Bridge Motor Driver (DRV8871)

An **H-bridge** is a circuit that allows current to flow through a motor in either direction, enabling forward and reverse:

```
     +V ─────┬──────────┬───── +V
              │          │
           ┌──┴──┐   ┌──┴──┐
           │ SW1 │   │ SW2 │     ← High-side switches
           └──┬──┘   └──┬──┘
              │          │
              ├──[MOTOR]─┤       ← Current flows L→R or R→L
              │          │
           ┌──┴──┐   ┌──┴──┐
           │ SW3 │   │ SW4 │     ← Low-side switches
           └──┬──┘   └──┬──┘
              │          │
     GND ─────┴──────────┴───── GND

Forward:  SW1+SW4 ON, SW2+SW3 OFF  (current flows left to right)
Reverse:  SW2+SW3 ON, SW1+SW4 OFF  (current flows right to left)
Brake:    SW1+SW2 ON (or SW3+SW4)  (motor shorted, resists motion)
Coast:    All OFF                    (motor free-spins)
```

The **DRV8871** simplifies this to two input pins (IN1, IN2):
- `IN1=PWM, IN2=LOW` → Forward at PWM duty cycle
- `IN1=LOW, IN2=PWM` → Reverse at PWM duty cycle
- `IN1=LOW, IN2=LOW` → Coast (stop)

### PWM (Pulse Width Modulation)

**PWM** controls motor speed by rapidly switching the motor on and off. The **duty cycle** (percentage of time "on") determines the average voltage, which determines speed:

```
100% duty (full speed):
    ████████████████████████████████

 50% duty (half speed):
    ████        ████        ████

 25% duty (quarter speed):
    ██              ██              ██

  0% duty (stopped):
    ________________________________
```

DARO uses 20kHz PWM (above human hearing) with 8-bit resolution (0-255 steps).

### Differential Drive Kinematics

**Differential drive** means two independently driven wheels. Steering happens by running wheels at different speeds:

```
       Forward          Turn left        Spin in place
    ┌───────────┐    ┌───────────┐    ┌───────────┐
    │  L=1  R=1 │    │ L=0.3 R=1 │    │ L=-1  R=1 │
    │  ↑     ↑  │    │  ↑     ↑  │    │  ↓     ↑  │
    │  │     │  │    │  ·     │  │    │  │     │  │
    │  ○     ○  │    │  ○     ○  │    │  ○     ○  │
    └───────────┘    └───────────┘    └───────────┘
      Straight         Curves left      Rotates in place
```

**The conversion from Twist to wheel speeds:**

```
left_wheel  = (v - ω × separation / 2) / radius      [rad/s]
right_wheel = (v + ω × separation / 2) / radius      [rad/s]
```

Where:
- `v` = `linear.x`, forward speed in m/s
- `ω` = `angular.z`, turn rate in rad/s (positive = turn left)
- `separation` = 0.2413 m between the wheels, `radius` = 0.045 m

**Intuition:** when the robot turns, each wheel drives around its own circle. The outer wheel's circle is bigger, so it must go faster. `ω × separation / 2` is exactly how much faster or slower each wheel goes than the middle of the robot. Dividing by the radius turns "meters along the floor" into "how fast to spin".

**Worked example**, 0.2 m/s forward while turning left at 0.5 rad/s:
```
ω × separation / 2 = 0.5 × 0.2413 / 2 = 0.060 m/s
left  = (0.2 - 0.060) / 0.045 = 3.10 rad/s
right = (0.2 + 0.060) / 0.045 = 5.79 rad/s     ← outer wheel, faster
```

> **How this changed:** the first version used `left = linear.x - angular.z` and sent the result straight to the motors as power. That ignores the robot's real size and treats "0.3 m/s" as "30% power". It feels fine with a joystick, because *you* are the feedback. Nav2 takes the numbers literally, so it needs real units.

### Deadband

**Deadband** (also called "dead zone") is a region around zero where small inputs are ignored:

```
Input:   ─────────╱─────────
                 ╱
Output:  ───────╱───────────
               ╱
         ─────╱─────────────
         -1  -db  0  +db  +1
              ↑       ↑
              deadband region (output = 0)
```

**Why?** Joystick sticks rarely return exactly to 0.0 when released — they might rest at 0.02 or -0.01. Without a deadband, the robot would creep. DARO ignores small values in two places: the controller driver (`joy_node`) ignores tiny stick movements, and `twist_to_drv` treats any wheel request below `min_wheel_rad_s = 0.3` (about 1.4 cm/s) as stop.

### Slew Rate Limiting

**Slew limiting** restricts how fast a value can change per unit time. It smooths abrupt commands to prevent:
- Mechanical shock (gears, belts)
- Current spikes (can brown out the battery or ESP32)
- Wheel slip (tires lose traction under instant torque)

```
Without slew limiting:          With slew limiting:

    1.0 ┤     ┌──────           1.0 ┤        ╱──────
        │     │                     │      ╱
    0.5 ┤     │                 0.5 ┤    ╱
        │     │                     │  ╱
    0.0 ┤─────┘                 0.0 ┤─╱
        └─────────── time           └─────────── time
        Instant jump                Gradual ramp
```

DARO limits two different things, in `twist_to_drv.yaml`:

| Setting | Value | What it limits |
|---------|-------|----------------|
| `accel_rad_s2` | 10 | How fast the *requested speed* may rise |
| `decel_rad_s2` | 40 | How fast it may fall. Higher, because stopping should be quick |
| `duty_slew_per_s` | 3.0 | How fast *motor power* may rise, which limits current spikes |

From the top wheel speed of 18 rad/s, the request ramps to zero in 18 / 40 = 0.45 s.

### Reversing Direction

Jumping from forward to reverse makes the motor fight its own motion, which causes a large current spike. So a reversal ramps down to zero first, then up the other way:

```
Requested:  +6 rad/s → (wants -4)

Instant:    +6 → -4                  high current spike
Ramped:     +6 → ramp down → 0 → ramp up → -4
```

If a wheel is still rolling the old way when the new direction begins, it is braked with at most 15% reverse power until it has nearly stopped. That is gentle enough to avoid the spike. It used to just coast, which could go wrong: see example 9 in §16.

### Command Timeout (Watchdog)

A **watchdog** is a timer that must be reset regularly. If nobody resets it, it assumes something broke and takes the safe action. DARO has four, each catching a failure the others can't see:

| Watchdog | Where | Trips after | Catches |
|----------|-------|-------------|---------|
| Command | Pi, `twist_to_drv` | 0.3 s without `/cmd_vel` | Controller disconnected, Nav2 crashed |
| Controller | Pi, `drive_mode` | 0.5 s without `/joy` or `/cmd_vel_joy`, in auto | Nobody can take over, so Nav2 must not keep driving |
| Encoder | Pi, `twist_to_drv` | 0.35 s without encoder data | Sensor or serial failure: the speed is unknown |
| Drive message | ESP32 | 0.25 s without `drv2` | The Pi, bridge or cable has died |

**Principle: put the last line of defense closest to the danger.** The ESP32 is the only part that can still act when the Pi is gone, so the final check has to live there.

**Tested on the stand, 31 December 2026**, with the wheels turning at 0.3 m/s. When `/cmd_vel` stopped, the Pi ended motor power after 0.31–0.36 s. When the Pi's drive program was paused, the ESP32 cut power by itself: the wheels were slowing within 0.4 s and still after 0.9 s. Each layer was tested with the other unable to help, because a backup you've never seen work is only a hope.

**A watchdog must be able to run.** The ESP32's drive check sits inside `loop()`, so anything that freezes the loop freezes the safety check too. That is why slow work is kept out of it.

**What a watchdog can't do:** it only notices *silence*. Messages that arrive on time but are wrong, or old, look healthy to it.

### Command Arbitration: Who Is Driving?

**The problem:** the controller and Nav2 both wanted to send `/cmd_vel`. Nothing chose between them, so the motors followed whichever message came last. An idle controller isn't silent either: it sends "speed 0" many times a second, so Nav2 would have stuttered or never moved.

**The idea:** give each driver its own topic and let one node, `drive_mode_node`, decide which one reaches the motors. Cruise control works the same way: you switch it on deliberately, and touching the brake always wins.

| Event | Result |
|-------|--------|
| DARO starts | Manual |
| Menu pressed, sticks at rest | Auto: Nav2 drives |
| Stick moved, or B pressed | Manual at once, and it *stays* manual |
| Controller lost for 0.5 s in auto | Stops, back to manual |
| Nav2 goes quiet | Stops |
| `drive_mode_node` crashes | `/cmd_vel` goes quiet, so the command watchdog stops the car |

**Why it stays manual:** if Nav2 took over again as soon as you let go of the stick, the car would drive off just when you thought you had stopped it. Giving control back must be deliberate. Engineers call this **latching**.

**Why not `twist_mux`?** It is ROS's standard tool and picks the source with the highest priority. Here the controller's constant zeros would always win, and the handover and lost-controller rules would still need their own node.

**How it was tested:** 18 tests of the rules alone (`test_drive_mode.py`), then the simulated car with a fake controller and a stand-in for Nav2 both sending at once. The first simulated run had three failures, and all three came from the *test*: it had driven the car into an obstacle. When a check fails, ask whether the code or the check is wrong.

**Then with the real Nav2:** a goal sent in manual left the car still, a takeover mid-route worked, and Menu let Nav2 finish the same goal. Killing Nav2's driving program stopped the car, which took about 1.8 s to come to rest.

**Two lessons from that test:**
- **A program can start and still be broken.** AMCL ran until the first LiDAR scan, then died: it had been built against a newer message library than the one installed. Linux only looks up some functions when they are first called. Update ROS packages together, not one at a time.
- **Test your explanation, not just your fix.** The 20 cm position error looked like the turning-point bug alone. Trying the fix on a copy showed that it removed only part of the error, so there was more to find.

---

## 7. Closed-Loop Wheel Speed Control

**In one sentence:** the robot asks for a speed, measures the speed it got, and adjusts motor power until they match.

**Where it fits:** this is the top of the ACT stage. `/cmd_vel` comes in from above, encoder readings come in from the side, and motor power goes out to the ESP32.

- Code: `daro_actuation/wheel_speed_control.py` (the maths, no ROS) and `twist_to_drv_node.py` (the ROS wrapper)
- Settings: `daro_bringup/config/twist_to_drv.yaml`

### Open Loop vs Closed Loop

Imagine holding a car at 60 km/h.

- **Open loop:** tape over the speedometer and press the pedal a fixed amount. That works on one road, and fails on a hill.
- **Closed loop:** watch the speedometer and adjust. Hills, headwind and a heavy load sort themselves out.

DARO used to be open loop. The same power gives different speeds on carpet and tile, on a full or low battery, and even between the left and right wheels. A person with a joystick corrects for this without noticing. Nav2 can't: when it asks for 0.3 m/s, its plan assumes it gets 0.3 m/s.

```
              requested
/cmd_vel ──► wheel speed ──┬──► feedforward: "this speed usually needs X power" ──┐
             (geometry, §6)│                                                      ▼
                           └──► (+) ──► error ──► feedback: "add or remove a bit" ─(+)─► motor power
                                (-)                                                       │
                                 ▲                                                        ▼
                                 └──────── measured speed ◄── encoders ◄── wheels ◄── ESP32
```

### Step 1: Turn the Request into Wheel Speeds

Section 6 gives the formula. There is one addition: what if a wheel would need to go faster than the 18 rad/s limit?

Requesting 0.6 m/s while turning at 3 rad/s needs 5.29 rad/s on the left and 21.38 on the right.

| Approach | Left | Right | Result |
|----------|------|-------|--------|
| Limit only the wheel that is too fast | 5.29 | 18.0 | Wheel ratio changes, so the robot takes a **wider curve** than planned |
| Slow both by the same factor (DARO) | 4.45 | 18.0 | **Same curve**, driven more slowly |

**Principle:** when you can't do everything asked, decide which part matters most. Here, staying on the path matters more than speed.

### Step 2: Feedforward, the Educated Guess

```
power = ff_static + ff_per_rad_s × speed
      = 0.05      + 0.029        × speed
```

For 0.3 m/s (6.67 rad/s) that gives 0.05 + 0.193 = **0.243**, or about 24% power.

Feedforward is experience: "a speed like this usually takes this much pedal". It acts instantly because it doesn't wait for an error to appear. It is never exactly right, which is what step 3 is for.

### Step 3: Feedback, the Correction

DARO uses a **PI controller**, where `error = requested speed - measured speed`:

| Part | Setting | Intuition |
|------|---------|-----------|
| **P**, proportional | `kp = 0.03` | Reacts to the error *now*. A bigger error gets a bigger push. On its own it stops slightly short, because no error means no push |
| **I**, integral | `ki = 0.05` | Remembers error *over time*. If the wheel stays a little slow, it keeps adding power until it isn't |

**Why no D (derivative)?** Full PID adds a third term that reacts to how fast the error is changing. Encoder data arrives only 10 times a second, and differences between such readings are jumpy. A D term would mostly amplify that noise.

**Integral windup** is the classic trap. If a wheel is stuck, the integral keeps growing, and when the wheel frees itself all that stored push is released at once. DARO caps the integral (`integral_limit`), and stops adding to it while power is at its limit or the wheel is still speeding up to the requested speed. Being behind is normal then.

### Step 4: Getting a Stopped Wheel Moving

**Static friction** is higher than rolling friction. Think of pushing a heavy box: it takes a hard shove to start and much less to keep going. On the stand, DARO's wheels needed 25–30% power to start, yet about 7% held a slow 2.5 rad/s.

So starting is its own mode. The controller gives a short push (0.10 s), waits for the encoders (0.16 s), and pushes a little harder (14% more power) if nothing moved.

**It also remembers the floor.** Carpet takes more power than tile, both to start and to keep rolling. Whatever extra it took to break free is kept once the wheel turns, corrected while driving, and used for the next start. Changing your own settings from what you measure is called **adaptive control**. The memory is cleared after a fault or a restart. Section 16 has the stories behind both ideas (examples 1 and 10).

### Step 5: Know When to Give Up

Feedback control has a dangerous failure: **if the measurement is wrong, the controller works hard to do the wrong thing.** A dead encoder reads "not moving", so a naive controller would push harder and harder. DARO checks for this:

| Situation | What it does |
|-----------|--------------|
| No encoder data for 0.35 s | Motors off until data returns |
| Full allowed power for 1 s without turning | Motors off: stuck wheel or dead encoder |
| Turning against the command for 1 s *without slowing down* | Motors off: a motor or encoder sign is probably wrong |
| Any time | Power never exceeds `max_duty` (100% since 31 December 2026; 50% could not move the car on carpet) |

After a stuck or wrong-way fault, both motors stay off until the command returns to zero. The driver has to let go first, so the robot can't lurch back to life by itself.

**Why signs matter so much:** good feedback is *negative*: too fast leads to less power. Flip one encoder sign and it becomes *positive*: the wheel speeds up, the controller sees it "going backwards", and adds more. That is a runaway, and the third check exists to stop it.

### Delay Is the Enemy

The controller runs 50 times a second but gets fresh speeds only 10 times a second, so most of the time it is acting on old news. It is like adjusting a shower when the water takes a while to respond: turn the tap too eagerly and you swing between freezing and scalding. This is why the gains are small, and why fresher encoder data would help more than cleverer maths.

### Testing Without a Robot

`wheel_speed_control.py` doesn't import ROS. That is deliberate: the maths can be tested against a simulated motor in under a second, including cases that are awkward to stage for real, such as jammed wheels and reversed encoders.

```bash
cd pi/daro_ros2_ws/src/daro_actuation
python3 -m pytest test/test_wheel_speed_control.py
```

**Principle: separate the decision from the plumbing.** Logic that depends only on its inputs is easy to test, reuse and understand.

**Status:** drives on carpet, but with jerky starts. Smoother starts work in simulation and haven't been tried on the car yet. See `TODO.md`.

---

## 8. Sensors & Signal Processing

### Quadrature Encoders

An **encoder** is a disk with alternating transparent and opaque segments attached to the motor shaft. An optical sensor reads the pattern as the shaft spins:

```
    Encoder disk (simplified):
    ┌─┐ ┌─┐ ┌─┐ ┌─┐ ┌─┐
    │█│ │█│ │█│ │█│ │█│     ← alternating segments
    └─┘ └─┘ └─┘ └─┘ └─┘

    Channel A: ──┐  ┌──┐  ┌──┐  ┌──
                 └──┘  └──┘  └──┘
    Channel B:    ──┐  ┌──┐  ┌──┐  ┌──
                    └──┘  └──┘  └──┘
                 ↑
                 Phase offset = direction information
```

**Quadrature** means two channels (A and B) offset by 90°. This tells you both **speed** (pulse frequency) and **direction** (which channel leads).

DARO's encoders:
- **11 PPR** (pulses per revolution of the motor shaft)
- **30:1 gear ratio** (30 motor revolutions = 1 wheel revolution)
- **Half-quad decoding** (counts both edges of one channel = ×2 multiplier)
- **Total: 11 × 30 × 2 = 660 pulses per wheel revolution**

To convert ticks to distance:
```
distance_per_tick = (2π × wheel_radius) / ticks_per_rev
                  = (2π × 0.045m) / 660
                  = 0.000428 m/tick  (0.43 mm resolution)
```

### BMI160 IMU (Inertial Measurement Unit)

The **BMI160** is a 6-axis sensor:
- **Accelerometer** (3 axes): measures acceleration including gravity (m/s²)
- **Gyroscope** (3 axes): measures angular velocity (rad/s)

```
        Z (up)
        │
        │    Y (left)
        │   ╱
        │  ╱
        │ ╱
        └──────── X (forward)

    Accelerometer at rest: ax≈0, ay≈0, az≈9.81 m/s² (gravity)
    Gyroscope at rest:     gx≈0, gy≈0, gz≈0 rad/s
```

**Raw sensor scaling (from registers to physical units):**
```
Accelerometer: ±2g range → raw_value × (9.80665 × 2 / 32768) = m/s²
Gyroscope:     ±2000°/s  → raw_value × (2000 / 32768 × π/180) = rad/s
```

> **Fixed, not yet confirmed on the real sensor:** the firmware used to convert with ±250°/s although the sensor is set to ±2000°/s, so turn rates came out 8× too small. It now reads both ranges back from the chip at startup and won't use the IMU if they differ. See the worked example in §16.

**Why the IMU matters for DARO:** The gyroscope's Z-axis gives **yaw rate** (how fast the robot is turning). Wheel encoders estimate turning from the difference in wheel speeds, but this is noisy (wheel slip, uneven surfaces). The gyroscope gives a direct measurement of rotation — the EKF fuses both for a better estimate.

**Covariance values** set in `imu_json_node`:
- Angular velocity noise: 0.05 °/s = 8.7×10⁻⁴ rad/s → covariance (squared) ≈ 7.6×10⁻⁷ rad²/s²
- Linear acceleration noise: 0.003 → covariance ≈ 9×10⁻⁶ (not used by the EKF)

These tell the EKF how much to trust each measurement. Smaller means "trust me more".

### VL53L0X Time-of-Flight Sensor

**Time-of-Flight (ToF)** measures distance by timing how long a laser pulse takes to bounce back:

```
    Sensor ──── laser pulse ────► Wall
                                   │
    Sensor ◄─── reflected ─────────┘

    distance = (speed_of_light × round_trip_time) / 2
```

Range: 35mm to 2000mm, accuracy ±3%. Intended for close-range obstacle detection. Its readings reach `/tof/range`, but nothing acts on them yet.

### I2C Bus

**I2C** (Inter-Integrated Circuit, pronounced "eye-squared-see") is a two-wire serial protocol used to connect sensors:

```
    ESP32           BMI160          VL53L0X
    ┌───┐           ┌───┐           ┌───┐
    │SDA├───────────┤SDA├───────────┤SDA│    ← data line (bidirectional)
    │SCL├───────────┤SCL├───────────┤SCL│    ← clock line (master drives)
    └───┘           └───┘           └───┘
                    addr=0x68       addr=0x29
```

Each device has a unique **address**. The ESP32 (master) selects which device to talk to by address. All devices share the same two wires (SDA for data, SCL for clock).

**I2C bus recovery:** Sometimes a sensor holds SDA low (stuck bus). DARO's `I2CBus` class detects this and sends clock pulses to unstick it — a common embedded systems technique. Since both wires rest high, a line that is low between transfers means the bus is stuck, and the firmware checks that before each IMU read.

**A failed read must look like a failure.** Nobody driving the data line reads as all 1s, which decodes to -1, a believable "almost zero". The firmware therefore checks that each transfer succeeded, and rejects all 1s and a reading with no gravity at all.

---

## 9. Odometry: Where Am I?

**Odometry** is the process of estimating position from motion measurements. DARO uses **dead reckoning** — integrating wheel motion over time.

### Differential Drive Odometry Math

Given encoder readings at each timestep:

```
left_dist  = Δleft_ticks  × (2π × wheel_radius / ticks_per_rev)
right_dist = Δright_ticks × (2π × wheel_radius / ticks_per_rev)

avg_dist = (left_dist + right_dist) / 2        ← how far forward
Δyaw     = (right_dist - left_dist) / wheel_separation  ← how much turned

mid_yaw  = yaw + Δyaw / 2                      ← heading during this step
x += avg_dist × cos(mid_yaw)                   ← update position
y += avg_dist × sin(mid_yaw)
yaw += Δyaw
```

**Why `mid_yaw`?** The robot turns during the step. Using the midpoint heading (average of start and end) gives a better straight-line approximation than using either endpoint alone. This is a first-order correction to the **arc approximation** of circular motion.

### Dead Reckoning Drift

Dead reckoning **accumulates error** over time because:
- Wheel slip (carpet vs. tile)
- Wheel diameter variations (manufacturing tolerance)
- Uneven surfaces (one wheel higher than the other)

```
Real path:        Dead-reckoned estimate:

    ╭──╮              ╭──╮
   ╱    ╲            ╱    ╲
  │      │          │      ╲
  │      │          │       ╲     ← drift accumulates
   ╲    ╱            ╲       │
    ╰──╯              ╰──────╯
```

This is why we need **sensor fusion** (EKF) and **SLAM** — to correct the drift.

---

## 10. Sensor Fusion & the EKF

### The Problem

Each sensor gives an incomplete, noisy picture:
- **Wheel encoders:** Good short-term position, but drift over time
- **IMU gyroscope:** Good rotation rate, but integrating it gives unbounded drift
- **LiDAR + SLAM:** Good absolute position, but only ~1 Hz and can fail in featureless areas

### The Solution: Extended Kalman Filter (EKF)

The **Kalman Filter** is an algorithm that optimally combines multiple noisy measurements into a single best estimate. "Optimal" means it minimizes the expected squared error, given known noise characteristics.

**Conceptually:**

```
                    ┌─────────────────┐
  /wheel/odom ────►│                  │
  (position,       │   EKF            │──── /odom
   velocity)       │   (robot_        │     (best estimate of
                   │    localization) │      position + velocity)
  /imu/data_raw ──►│                  │
  (angular         │                  │──── TF: odom → base_link
   velocity)       └─────────────────┘
```

### How the EKF Works (Intuition)

1. **Predict:** Using the motion model (kinematics), predict where the robot should be
2. **Update:** When a sensor measurement arrives, correct the prediction
3. **Weight by confidence:** Trust more accurate sensors more (via covariance matrices)

```
Step 1: Predict (from motion model)
    "Based on wheel encoders, I think I moved 0.1m forward"
    Confidence: ±0.02m (encoders are pretty good short-term)

Step 2: IMU Update
    "My gyro says I turned 0.05 rad/s"
    The EKF blends this with the encoder-derived turn rate

Step 3: Result
    "Best estimate: moved 0.098m forward, turned 0.048 rad/s"
    New confidence: ±0.015m (better than either sensor alone!)
```

### What "Trust" Means in Numbers

Trust is a covariance, and the filter weighs measurements by it. For turn rate, DARO's settings are:

```
wheel odometry:  0.10        rad²/s²
gyroscope:       0.00000076  rad²/s²     ← trusted about 130,000× more
```

Saying "believe the gyro over the wheels when turning" is sensible, because wheels slip and gyros don't. But **a filter can't tell a confident sensor from a correct one.** Feed it a precise sensor with the wrong scale and it will follow the error faithfully. Calibrate first, then fuse.

> **Current state (confirmed on the car, 31 December 2026):** the IMU works and its scale looks right, but the EKF in the repo still ignores it. Its messages say they come from a frame called `imu_link`, and the URDF doesn't define one, so the EKF can't tell which way the sensor faces. That is the likely reason the first map was ruined (§16, example 7). The mapping run that worked used a temporary node on the Pi that removes the sensor's tilt and resting offset. Moving that into the repo is still to do.

### EKF Configuration in DARO

The `ekf.yaml` configuration tells `robot_localization` which state variables to fuse from each sensor:

```yaml
# 15 state variables: x, y, z, roll, pitch, yaw, vx, vy, vz, vroll, vpitch, vyaw, ax, ay, az
odom0_config: [
  true,  true,  false,   # x, y, z          ← use x,y from wheel odom
  false, false, true,    # roll, pitch, yaw  ← use yaw from wheel odom
  true,  false, false,   # vx, vy, vz       ← use forward velocity
  false, false, true,    # vroll, vpitch, vyaw ← use yaw rate
  false, false, false    # ax, ay, az        ← don't use acceleration
]
```

**Why `two_d_mode: true`?** DARO is a ground robot — it doesn't fly. Constraining the filter to 2D (x, y, yaw) prevents Z-axis drift from accumulating.

---

## 11. SLAM: Mapping the Unknown

### What is SLAM?

**SLAM (Simultaneous Localization And Mapping)** solves the chicken-and-egg problem:
- To build a map, you need to know where you are
- To know where you are, you need a map

SLAM solves both simultaneously.

### How SLAM Toolbox Works

DARO uses **SLAM Toolbox** with the `async_slam_toolbox_node` in mapping mode. Here's the conceptual pipeline:

```
Step 1: Receive LiDAR scan
    360° range measurements at 10Hz

Step 2: Transform scan to robot frame
    Using TF: laser → base_link
    (LiDAR is mounted above the wheel axle, facing backwards)

Step 3: Scan matching
    Compare current scan against previously seen scans
    Find the transformation (translation + rotation) that
    makes the current scan align best with the map

Step 4: Graph optimization
    Build a "pose graph" — nodes are robot poses, edges
    are scan-matching constraints between them
    Optimize the whole graph to minimize total error

Step 5: Generate occupancy grid
    Project all aligned scans onto a 2D grid
    Each cell: occupied (wall), free (laser passed through),
    or unknown (never observed)

Step 6: Publish
    /map  — the occupancy grid (for path planning, visualization)
    TF: map → odom  — corrects odometry drift
```

### Scan Matching (The Core of SLAM)

**Scan matching** finds how much the robot moved between two LiDAR scans by finding the transformation that best aligns them:

```
Scan at t=0:              Scan at t=1:              Aligned:

    ╱╲                        ╱╲                      ╱╲
   ╱  ╲                      ╱  ╲                    ╱  ╲
  │    │                    │    │                   │    │
  │    │                    │    │                   │    │ ← scans overlap
  ╰────╯                    ╰────╯                   ╰────╯

  Robot here ─►             Robot here ─►           "Robot moved 0.3m right"
```

SLAM Toolbox uses **Ceres Solver** for the optimization — a nonlinear least-squares solver from Google that finds the transformation minimizing the scan alignment error.

### The Pose Graph

As the robot drives around, SLAM builds a **graph**:

```
    [Pose 1] ──match──► [Pose 2] ──match──► [Pose 3]
        │                                       │
        │                                       │
        └──────── loop closure ─────────────────┘
                  "I've been here before!"
```

**Loop closure** is when the robot recognizes it has returned to a previously visited location. This constrains the graph and corrects accumulated drift — the entire path estimate snaps into consistency.

### The TF Chain

SLAM publishes one critical transform: `map → odom`. Here's why:

```
map frame (global, corrected)     The "true" world coordinate frame.
    │                              SLAM corrects this continuously.
    │  map → odom
    │  (SLAM correction — compensates for odometry drift)
    ▼
odom frame (local, smooth)        The odometry frame. Smooth but drifts.
    │                              EKF publishes this at 20Hz.
    │  odom → base_link
    │  (EKF — fused wheel + IMU)
    ▼
base_link (robot body)            Midway between the drive wheels.
    │
    │  base_link → laser
    │  (static, from URDF: 41mm up, turned 180°)
    ▼
laser frame                       Where the LiDAR physically is.
```

**Key insight:** The `odom` frame is smooth (no jumps) but drifts. The `map` frame is accurate (corrected by SLAM) but can jump when loop closures happen. By separating them, the robot gets smooth local motion (important for control) AND globally accurate position (important for navigation).

---

## 12. TF Transforms: Frames of Reference

### What is a Transform?

A **transform** describes the position and orientation of one coordinate frame relative to another. In robotics, every sensor has its own frame:

```
The LiDAR measures distances relative to itself.
But we need distances relative to the robot center.
The transform base_link → laser tells us the offset.
```

### TF2 in ROS2

**TF2** is ROS2's coordinate frame library. It maintains a tree of transforms that any node can query:

```python
# "Where is the laser frame relative to the map frame, right now?"
transform = tf_buffer.lookup_transform("map", "laser", time)
```

TF2 automatically chains transforms: `map → odom → base_link → laser`.

### DARO's Transform Publishers

| Transform | Publisher | Type | Rate |
|-----------|----------|------|------|
| `map → odom` | SLAM Toolbox when mapping, AMCL when navigating | Dynamic | Ongoing |
| `odom → base_link` | EKF (`wheel_odom_node` in simulation) | Dynamic | 20 Hz |
| `base_link → laser` | robot_state_publisher, from the URDF | Static | Once |
| `base_link → wheels` | robot_state_publisher, from encoder angles | Dynamic | 10 Hz |

**Rule: each transform has exactly one owner.** If two nodes publish the same one, the robot appears to jump between two positions many times a second. That is why navigation mode starts AMCL *instead of* SLAM Toolbox, and why `wheel_odom_node` has `publish_tf: false` on the real car.

### A Wrong Transform Gives Confident Nonsense

The LiDAR is mounted facing backwards, but until December 2026 the URDF said it faced forwards. Nothing crashed. Every wall was simply reported on the opposite side of the robot. Transforms describe the physical world, and software has no way to notice when that description is false. So check them against reality: put a box in front of the robot and see where it appears in RViz.

Maps made before that correction should be recorded again.

### The Zero-Timestamp Bug

We encountered a real bug: `robot_state_publisher` published `base_link → laser` as a static transform with timestamp 0. SLAM Toolbox does time-stamped lookups (e.g., "where was base_link → laser at the time this scan was captured?") and a zero timestamp meant the transform was "earlier than all data in the transform cache."

**Fix at the time (February 2026):** an extra `static_transform_publisher` node for the same transform.

**What happened next:** the extra node was removed in March 2026 (commit `0361ec5`), and `robot_state_publisher` alone now provides the transform. TF2 treats static transforms as valid at *all* times, so the zero timestamp may not have been the real cause.

**Lesson:** a fix that makes a symptom go away doesn't prove the explanation. Having the same number in two places also meant two places to get wrong. The LiDAR position now comes only from the URDF.

---

## 13. Navigation with Nav2

**In one sentence:** given a saved map and a goal, Nav2 works out where the robot is, plans a route, and streams `/cmd_vel` commands until it arrives.

**Where it fits:** Nav2 covers the DECIDE stage, and its AMCL node finishes ESTIMATE. Everything below `/cmd_vel` stays the same: Nav2 takes the joystick's place.

> **Status:** configured, but there is no record yet of a successful autonomous run on the real car. In March 2026 startup stopped at the map server, and the cause was never pinned down. A later commit delays Nav2's start by 15 seconds to give the Pi time to settle. Whether that fixed it still needs checking.

- Launch: `daro_nav/launch/nav.launch.py` (everything), which includes `nav2_stack.launch.py` (Nav2 only)
- Settings: `daro_nav/config/nav2_params.yaml`

### The Big Picture

```
saved map ──► map_server ──► /map ──────┬───────────────┐
                                        ▼               ▼
/scan ────────────────────────────► AMCL          global costmap ──► PLANNER
/odom TF (EKF) ───────────────────► "where am I       "where is      "which route?"
                                     on the map?"      it safe?"           │ path
                                        │                                  ▼
                                        └─ TF: map → odom ──────────► CONTROLLER ──► /cmd_vel
/scan ────────────────────────────► local costmap ──────────────────► "what speed
                                    "what is near me now?"             right now?"

              BT NAVIGATOR runs the whole sequence, and calls for recovery when stuck
```

Planner and controller split the work like a sat-nav and a driver. The sat-nav picks the roads. The driver handles the pedestrian who just stepped out.

### AMCL: Finding Yourself on a Known Map

SLAM builds a map while finding its place in it. **AMCL** (Adaptive Monte Carlo Localization) has the easier job: the map is finished, and it only has to find the robot.

It uses a **particle filter**. Picture waking up in a building you have a floor plan for:

1. **Guess:** scatter 100–300 "maybe I'm here" pins (particles) on the map
2. **Move:** when the robot moves, move every pin the same way, plus a little randomness because odometry isn't perfect
3. **Check:** for each pin, ask "if I were here, would the LiDAR see what it sees now?"
4. **Resample:** drop the poor matches and multiply the good ones

After some driving, the pins gather around the true position.

**How this differs from the EKF (§10):** the EKF keeps *one* best guess with an uncertainty around it. A particle filter keeps *many* guesses, so it can hold "I'm in this corridor or that identical one" until the evidence decides.

**You have to give it a starting point.** DARO's settings assume the robot starts at the map's origin. If it doesn't, use "2D Pose Estimate" in RViz, or AMCL will search around the wrong place.

AMCL publishes `map → odom`, the same transform SLAM Toolbox publishes when mapping. Only one may run at a time (§12).

### Costmaps: Where Is It Safe?

A **costmap** is a grid of 5 cm cells, each holding a price for driving there. Walls are forbidden, open floor is free, and cells near walls are expensive.

| | Global costmap | Local costmap |
|---|---|---|
| Covers | The whole map | A 3 × 3 m window that moves with the robot |
| Updates | 1 Hz | 5 Hz |
| Used by | The planner | The controller |
| Layers | Saved map + live LiDAR + inflation | Live LiDAR + inflation |

**Inflation** is the clever part. Planning for a robot with a real shape is hard, and planning for a single point is easy. So obstacles are "fattened" by 30 cm with a cost that fades with distance, and the planner can find a cheap path for a point. The result keeps its distance from walls without being told to.

### Planner: Choosing the Route

`NavFn` with **A\*** searches the global costmap for the cheapest path. A* explores outward from the start but tries cells that seem closer to the goal first. It is like walking toward a tower you can see and only backing up when a wall is in the way.

### Controller: Choosing the Speed, 20 Times a Second

DARO uses **DWB**, based on the Dynamic Window Approach. Each cycle it:

1. **Samples** speeds the robot could reach: 20 forward speeds × 20 turn rates
2. **Simulates** each for 1.5 s: "if I did this, where would I end up?"
3. **Scores** each with *critics*: near the path? near the goal? pointing the right way? hitting anything?
4. **Sends** the best one as `/cmd_vel`, then throws the rest away and starts again

**Principle: plan ahead, commit to one step, re-plan.** The prediction never has to be perfect, because it gets replaced 50 ms later.

This is also why Section 7 had to come first. DWB's simulation assumes the wheels deliver the speed it asks for. If 0.3 m/s really produced 0.5, every prediction would be wrong.

The limits in the two layers fit together:

| Nav2 asks for at most | Wheel speed needed | Wheel limit |
|---|---|---|
| 0.3 m/s straight | 6.67 rad/s | 18 rad/s |
| 0.3 m/s + 1.0 rad/s turn | 9.35 rad/s (outer wheel) | 18 rad/s |

### Behavior Tree: Running the Show

A **behavior tree** is a flowchart that is re-checked constantly. Nav2's default one is roughly:

```
Navigate to goal
├── Normally: re-plan about once a second, and follow the path
└── If that fails: clear the costmaps → spin → wait → back up → try again
```

The recovery steps mirror what you'd do when stuck: forget old assumptions, look around, wait for someone to move, step back.

### Lifecycle Nodes: Starting in the Right Order

Nav2's nodes depend on each other. AMCL needs a map, and the planner needs AMCL. Rather than hoping they start in a good order, each one moves through set states:

```
unconfigured ──configure──► inactive ──activate──► active
```

A `lifecycle_manager` walks the list in order: map_server, AMCL, controller, smoother, planner, behaviors, navigator, velocity smoother. **If one fails, the whole startup stops.** That makes debugging simpler than it looks: find the *first* failure and ignore everything after it.

```bash
ros2 lifecycle get /map_server      # should say: active [3]
```

### Trying It

Make and save a map first (§11). None is stored in the repository, so you always pass the path:

```bash
ros2 launch daro_nav nav.launch.py map:=/home/pi/maps/my_map.yaml
```

Start with the wheels off the ground and someone ready to cut motor power.

### Known Gaps Before Driving on the Floor

These come from reading the code on 31 December 2026:

| Gap | Why it matters | Likely fix |
|-----|----------------|------------|
| Joystick and Nav2 both published `/cmd_vel` | They interrupted each other, and nothing decided who won | Fixed in code by `drive_mode_node` (§6) and tested with real Nav2 in simulation; not yet tried on the car |
| The velocity smoother's output wasn't connected | It ran, but had no effect | Connected, and tested with real Nav2 in simulation |
| `base_link` was the middle of the chassis, but DARO turns around its wheel axle, 7.3 cm further back | Half a turn put the position 15 cm out in simulation | Fixed: `base_link` is now on the axle (§16, example 8); not yet tried on the car |
| AMCL is still up to 23 cm out in simulation, even on a perfect map | Enough to clip a doorway | Tune AMCL. The simulator has no gyro, so its heading is worse than the real car's |
| The car could freeze while Nav2 was driving | One wheel dragged the other along, and the motor safety check cut the power | Fixed: a wheel that must reverse is now braked (§16, example 9); tested in simulation, not yet on the car |
| Nav2 gets stuck beside a box in simulation | The motors work, but every move Nav2 considers would touch the box ("No valid trajectories") or it stops making progress | Cause not found yet. It happens with the old and the new motor code |
| The safety outline was 24 cm wide and centred on the wrong point | Nav2 could think a gap fits when it doesn't | Fixed: measured outline (25 cm wide), and Nav2 now checks all of it, not just `base_link` |
| A bumper press doesn't hold the car stopped | The next drive message, 20 ms later, overrides the stop | Latch the stop in the firmware |
| Neither the ToF sensor nor the bumper feeds the costmaps | Nav2 only sees obstacles at the LiDAR's own height | Add them as obstacle sources |

---

## 14. Simulation with Gazebo

### Why Simulate?

Testing on real hardware is slow (flash firmware, unplug cables, charge batteries) and risky (robot can fall off tables). Gazebo provides:
- **Physics engine** — gravity, friction, collisions
- **Sensor simulation** — simulated LiDAR generates realistic `/scan` data
- **Reproducibility** — same test, same results, every time

### DARO's Simulation Architecture

```
┌─ Gazebo Harmonic ──────────────────────────────────────┐
│  test_world.sdf: 3 boxes, 3 walls, 1 pillar            │
│  daro.sdf:       body, 2 wheels, caster, LiDAR         │
│  Physics: gravity, friction, collisions                │
└──────┬──────────────────────────▲──────────────────────┘
       │ /scan, /clock,           │ motor torque
       │ wheel angles             │
┌──────▼──────────────────────────┴──────────────────────┐
│  gz_bridge: translates Gazebo messages ↔ ROS2 messages │
└──────┬──────────────────────────▲──────────────────────┘
       │                          │
┌──────▼──────────────────────────┴──────────────────────┐
│  sim_esp32: pretends to be the ESP32                   │
│  takes drv2 commands, sends back encoder counts,       │
│  and has the same 250 ms timeout                       │
└──────┬──────────────────────────▲──────────────────────┘
       │ /esp32/rx_json/enc       │ /esp32/tx_json
┌──────▼──────────────────────────┴──────────────────────┐
│  The REAL nodes, with their REAL settings:             │
│  enc_json, twist_to_drv, wheel_odom, SLAM Toolbox      │
└────────────────────────────────────────────────────────┘
```

**Principle: fake as little as possible, as low down as possible.** An earlier version used Gazebo's built-in DiffDrive plugin, which moved the robot perfectly and skipped DARO's own drive code. Now only the ESP32 is replaced, so a bug in the speed controller shows up in simulation too. `sim_esp32` even copies the real car's reversed motor wiring.

**What is not simulated:** the IMU, EKF, ToF sensor, bumper and serial link. Here `wheel_odom` provides `/odom` directly. The simulator therefore can't reveal the gyro problem in §16.

**Checking against the truth:** Gazebo knows exactly where the robot is and publishes it on `/ground_truth`. Comparing that with `/odom` shows how much dead reckoning drifts, which you can't easily measure in a real room.

---

## 15. System Configuration & Deployment

### udev Rules: Stable Device Names

Linux assigns USB serial ports dynamically (`/dev/ttyUSB0`, `/dev/ttyUSB1`) based on enumeration order, which can swap between reboots.

**Solution:** udev rules that create stable symlinks based on hardware serial numbers:

```
/dev/esp32 → ttyUSB0    (always the ESP32, based on serial "0001")
/dev/lidar → ttyUSB1    (always the LiDAR, based on serial "040dc1...")
```

### Configuration Hierarchy

```
system.env                    ← Hardware-specific (USB serials, IPs)
    │
    ▼
setup_system.sh              ← Applies system config (udev, bashrc)
    │
    ▼
defaults.py                  ← Launch-time defaults (ESP_PORT, BAUD)
    │
    ▼
config/*.yaml                ← Node parameters (EKF weights, SLAM tuning)
    │
    ▼
launch/*.launch.py           ← Node composition (what runs together)
```

### Launch File Composition

There are three ways to run the robot, built from shared pieces:

```
daro_slam/slam.launch.py             ← "Build a map"
├── daro_bringup/daro.launch.py      ← Hardware: bridge, joystick, drive, sensors, wheel odometry
├── lidar.launch.py                  ← LiDAR driver
├── localization.launch.py           ← EKF
└── slam_core.launch.py              ← Robot model (TF) + SLAM Toolbox

daro_nav/nav.launch.py               ← "Drive to a goal on a saved map"
├── daro.launch.py, lidar.launch.py, localization.launch.py     (same as above)
├── slam_core.launch.py              ← Robot model only, SLAM Toolbox switched off
└── nav2_stack.launch.py             ← AMCL + Nav2, started after 15 s

daro_sim/sim.launch.py               ← "Build a map in simulation"
├── Gazebo + gz_bridge + sim_esp32
├── twist_to_drv, enc_json, wheel_odom
└── slam_core.launch.py              ← Robot model (TF) + SLAM Toolbox
```

Run only one at a time. Two copies would fight over the serial port and publish the same topics twice.

---

## 16. Debugging Playbook

### Serial Issues

| Symptom | Diagnosis | Fix |
|---------|-----------|-----|
| `NEWLINES=N(!)` in bridge stats | ESP32 sending raw `Serial.println()` | Flash `main` firmware: `pio run -e main -t upload` |
| `cobs_fail` high, no `ok` | The ESP32 board's USB chip came up at the wrong speed (example 5) | The bridge reopens the port by itself; if it never recovers, check baud in `robot_config.cpp` matches `defaults.py` |
| Only about 1 message a second | The ESP32 is waiting on a stuck I2C bus (example 6) | Check the IMU wires |
| `crc_mismatch` high | Data corruption on USB | Shorter cable, USB hub with power, check TX buffer size |
| Bridge crashes with `NoneType` | `.warn()` deprecated in ROS2 Jazzy | Use `.warning()` instead |

### SLAM Issues

| Symptom | Diagnosis | Fix |
|---------|-----------|-----|
| "timestamp earlier than transform cache" | TF not being published | Check `odom→base_link` exists with `ros2 run tf2_tools view_frames` |
| "queue is full" | TF missing, scans pile up | Same as above — SLAM can't process scans without TF |
| Map not updating | A transform between `odom` and `laser` is missing | `ros2 run tf2_ros tf2_echo odom laser`, and check `robot_state_publisher` is running |
| Robot jumps in map | Loop closure correction | Normal behavior — `map→odom` adjusts |

### LiDAR Issues

| Symptom | Diagnosis | Fix |
|---------|-----------|-----|
| `SL_RESULT_OPERATION_TIMEOUT` | Wrong port or baud | Check `ls -la /dev/lidar`, verify `lidar.yaml` serial_port |
| Scans at 0 Hz | sllidar_node crashing in loop | Check `dmesg` for USB errors, replug LiDAR |
| Wrong params file loaded | Launch arg name collision | Use unique arg names (`lidar_params`, not `params_file`) |

### TF Issues

| Symptom | Check | Fix |
|---------|-------|-----|
| "Could not get transform" | `ros2 run tf2_tools view_frames` | Identify which link in the chain is missing |
| `buffer_length: 0.000` | Is it a static transform? | Normal for static transforms, which are sent once |
| Duplicate transforms | Two nodes publishing same TF | Set `publish_tf: false` on the redundant one |
| Obstacles appear on the wrong side | Put a box in front of the robot and look in RViz | Correct the `laser` joint in the URDF |

### Driving Issues

| Symptom | Diagnosis | Fix |
|---------|-----------|-----|
| "Not driving: no fresh encoder data" | No messages on `/wheel/joint_states` | Check `enc_json_node` and the serial link |
| "Motors stopped: ... not turning at maximum power" | Stuck wheel, no motor power, or dead encoder | Free the wheel, then release the stick to reset |
| "Motors stopped: ... turning the wrong way" | A motor or encoder sign is wrong | Check the signs in `twist_to_drv.yaml` and `daro.yaml`. If they are right, something is pushing the wheel (example 9) |

### Nav2 Issues

| Symptom | Diagnosis | Fix |
|---------|-----------|-----|
| Nothing becomes active | Find the *first* node that failed | `ros2 lifecycle get /map_server`, then `/amcl`, and so on |
| Map server won't configure | Wrong map path | Pass a full path with `map:=` |
| Robot is in the wrong place on the map | Bad starting pose | "2D Pose Estimate" in RViz |

### Worked Examples: How Real Bugs Were Found

The tables help when you've seen a problem before. These show the thinking for when you haven't. The pattern is always the same: **symptom → suspects → evidence → cause → lesson.**

Examples 1 and 2 are rebuilt from commits, code comments and test notes, so the facts are recorded but the order of thinking is a reconstruction. Examples 3 and 4 come from a code review on 31 December 2026 and haven't been tested on the car.

#### 1. Slow moves jumped to twice the requested speed

- **Symptom:** on the stand, a request for 0.1 m/s reached up to 2.5 times that, and then the wheel stalled.
- **Suspects:** gains too high, a wrong power guess, or the starting push.
- **Evidence:** moves at 0.3 m/s overshot by only 8–13%. The trouble was limited to slow starts and turns, which pointed away from the normal control gains.
- **Cause:** the starting push stayed on until an encoder message confirmed movement. Those arrive every 0.1 s, so the wheel kept accelerating while the controller waited for news.
- **Fix:** push briefly, wait for a report, then push longer only if needed. Turning overshoot dropped from about 200% of the request to about 130%. Starts at 0.3 m/s got slightly worse, and the left wheel still jumps at 0.1 m/s.
- **Lesson:** don't act faster than you can see. And measure after a fix: this one was a trade-off, not a clean win.

#### 2. The right wheel twitched when the ESP32 started

- **Symptom:** the motor spun briefly at power-up, before any firmware ran.
- **Evidence:** only the right motor did it. Its pin, GPIO 14, doubles as a debugging (JTAG) pin that sits high during startup.
- **Cause:** the motor driver read that high signal as "go".
- **Also seen while flashing:** the pin stays high the whole time the ESP32 is in flashing mode, so the wheel spins if the motors have power.
- **Fix:** the first thing `setup()` does is pull all four motor pins low. This can only shorten the twitch, since the chip starts up before any code runs. A pull-down resistor or a different pin would.
- **Lesson:** hardware has behavior before your first line of code. Choose pins for anything that moves with that in mind.

#### 3. The gyro reads 8× too low (fixed, not yet confirmed on the real sensor)

- **Symptom:** none visible. It was found by reading code, which is why it matters.
- **Evidence:** the firmware converts raw readings assuming a ±250°/s range. The library it uses sets the sensor to ±2000°/s. 2000 / 250 = 8.
- **Cause:** the comment says "default ranges", but nobody had checked the library's default.
- **Fix:** convert with the real range, and read that range back from the chip at startup so the two can't drift apart again.
- **How to confirm:** turn the robot by hand through exactly 90° and add up the gyro readings. The old firmware should give about 11°, the new one about 90°.
- **Lesson:** a raw sensor number means nothing without its scale. Test every sensor against something you can measure yourself.

#### 4. The bug that was smaller than it looked

- **Claim:** after a serial dropout, the bridge could replay 4 seconds of old driving commands.
- **First reasoning:** its queue holds 200 messages, and they arrive 50 times a second. 200 / 50 = 4 s.
- **What that missed:** encoder data travels over the same cable. When it stops, the speed controller sends zero power after 0.35 s, so most of the queue says "stop".
- **Conclusion:** still worth fixing, but far less dangerous than it sounded.
- **Fix (31 December 2026):** the bridge empties its queue each time it reopens the port. An old drive command is worse than none, because a fresh one is at most 20 ms away.
- **Lesson:** judge a fault by what the whole system does, not one component. It works the other way too: two parts that are each fine can be dangerous together.

#### 5. Every message from the ESP32 was garbage

- **Symptom:** after a Pi restart, plenty of data arrived but none of it was readable.
- **Suspects:** a mismatched speed setting, a bad cable, or broken firmware.
- **Evidence:** the speed settings matched. The data still came in bursts every 0.1 s, so the firmware was running normally. But the bytes arrived at about 20,000 a second, and 115200 baud can't carry more than 11,520. Re-reading known-good messages at about 300,000 baud on the computer reproduced 99% of the garbage.
- **Cause:** the board's USB chip often comes up at the wrong speed when its port is opened, and stays there until the port is reopened. Why it does this is unknown.
- **Fix:** the bridge reopens the port when about 3 seconds of data contain nothing readable. On its first real startup it recovered after one reopening, 8 seconds after first connecting.
- **Lesson:** ask what the hardware *could* do. One impossible number ruled out most of the suspects.

#### 6. A sensor wire could freeze the motor safety timer

- **Symptom:** readable messages, but about 8 every 10 seconds instead of 190, and an IMU that reported almost exactly zero on every axis.
- **Evidence:** the raw data showed an I2C error, then a gap of exactly 1.00 s, over and over. Real accelerometers always feel gravity, so all zeros can't be a real reading.
- **Cause, in two parts:** the ESP32's I2C driver waits at least 1 second on a stuck bus, even though the library above it asks for 50 ms. The IMU library then ignores the failure and reports success. What made the bus stick is still to be confirmed. Tested one signal at a time, both wires work at the ESP32's end but the IMU never answers, which points to its ground wire, its solder joints or the IMU itself.
- **Why it matters:** the 0.25 s motor safety check runs in the same loop, so a stop could come a second late.
- **Fix (flashed 31 December 2026):** sensor reads moved to the other core, every read is checked, and a failed IMU is reset every 2 seconds. With the IMU still dead, the car's ESP32 sent wheel messages every 0.1 s without a pause, and no made-up IMU values.
- **Lesson:** don't let something unimportant block something critical. The IMU is helpful; stopping is essential.

#### 7. The map drew the same room at several angles
- **Symptom:** after a few minutes of driving, the walls appeared again and again, rotated around the car.
- **First clue:** the LiDAR was fine while parked, so the scans were good but were being placed at the wrong *heading*.
- **Evidence:** the EKF ignored the gyro (no `imu_link` frame), so heading came only from the wheels. On the next run everything was recorded. Over 37 m, the net turn was 183° by the wheels, 134° by the gyro, and 145° by the gyro with LiDAR corrections.
- **Likely cause:** on carpet, or against furniture, wheels slip. They then report a turn that never happened. SLAM can fix small heading errors by matching walls, but not large ones.
- **Fix:** wheels for distance, gyro for turning. The gyro also needed its resting offset removed: 0.01 rad/s sounds tiny, but it is 34° per minute.
- **Lesson:** pick the sensor that measures the thing you need most directly. And record raw data: it turns "the map looks bad" into numbers.

#### 8. The car was 15 cm away from where it thought it was
- **Symptom:** in simulation, Nav2 "arrived" about 20 cm from the goal, on a perfect map.
- **Suspects:** AMCL, the wheel measurements, or the car model.
- **Evidence:** a half turn on the spot needs no driving, so the position should not change. The true position of `base_link` moved 15 cm while the wheel odometry said 0. That is 2 × 7.3 cm, twice the distance from the axle to the middle of the chassis.
- **Cause:** wheel odometry tracks the point midway between the wheels. The URDF called a different point, the middle of the chassis, `base_link`. Both parts were right on their own; they disagreed about what the name meant.
- **Fix:** move `base_link` to the axle in the URDF and SDF. Same half turn, before and after: **15.2 cm → 0.5 cm**. The heading error stayed at about 15°, as expected: that is a separate error, from the wheels.
- **What the tests caught:** moving the origin also moved Nav2's outline, which then ended 6 cm short of the front of the car. A test that compares the outline with the model failed straight away.
- **Wrong turns:** I first blamed the turning point for the whole 20 cm, and the outline for Nav2 getting stuck. Measuring showed that AMCL adds its own error, and watching it live showed that our own motor safety check had cut the power.
- **Lesson:** every position needs an agreed reference point. When two parts disagree, turn the car on the spot: an error that appears *only* when turning points to the wrong centre.

**Try it:** hold a ruler flat and spin it around one end, then around its middle. Watch how far the *middle* travels each time. That is the whole bug.

#### 9. Told to spin, the car rolled straight on and froze
- **Symptom:** in simulation, Nav2 stopped moving in open floor. The log said a wheel was "turning the wrong way (check motor and encoder signs)", but the signs were right.
- **First theory:** a reversing wheel takes too long to coast to a stop, and the 1 s limit is too short.
- **Evidence against it:** four plain reversals all passed, the slowest with 0.02 s to spare. Close, but not the cause.
- **Evidence that found it:** a small "flight recorder" saved the seconds before the cutoff. Asked to spin right, the left wheel did +1.6 rad/s with 23% power, and the right wheel *also* did +1.6, with no power at all. It wasn't slowing down.
- **Cause:** a **deadlock**. The controller waited for the right wheel to stop before reversing it, while the left wheel kept the car rolling and dragged the right one along. The safety check was right that something was wrong; only its explanation was wrong.
- **Fix:** brake the wheel that has to reverse, and only count time when it isn't slowing down. Same start, same command: **0° turned → 276°**. On an open-floor Nav2 route, 3 of 5 goals → 5 of 5. With an encoder that really is reversed, the cutoff still works and comes slightly sooner.
- **The tempting wrong fix:** a longer time limit. The error would have appeared less often, and the car would have rolled further in a direction nobody asked for.
- **Lesson:** when a safety check fires, ask what it saw before you loosen it. And when two parts wait for each other, more patience never helps.

**Try it:** set `max_brake_duty` to 0 in `twist_to_drv.yaml` and run `python3 -m pytest -q test/test_wheel_speed_control.py` in `daro_actuation`. Which tests fail, and can you say why? Then put it back to 0.15.

#### 10. Jerky starts on carpet
- **Symptom:** on carpet, DARO lurched when it set off. One slow-start test had also been failing since the power limit was raised.
- **First guess:** the starting push is too strong.
- **Evidence:** a trace of power and speed on simulated carpet. The push did free the wheel, at 69% power. Then power fell to 12-22%, which is enough with the wheels in the air but not on carpet, so the wheel stopped and the whole start began again: lurch, stop, lurch.
- **Cause:** the controller threw away what it had just learned. Needing far more power than usual to start is a strong hint that it will need more to keep going.
- **Fix:** smaller steps up, keep the extra power after breaking free, and remember it. In Gazebo with carpet-like friction, the stall went from 0.52 s to none, and a second start took 0.15 s instead of 0.68 s.
- **What it cost:** the first start on carpet is a little slower to begin (0.68 s, was 0.39 s), and speed briefly goes 12-16% over the request (was 3%).
- **Wrong turns:** steps of 10% made the "wheel is jammed" cutoff too slow. A cleverer way to stop the overshoot broke the fix from example 9. Existing tests caught both.
- **Lesson:** look at what happens *after* the moment you suspect. And when a fix breaks a safety test, change the fix, not the test.

---

## 17. Glossary

| Term | Definition |
|------|------------|
| **Adaptive control** | Control that adjusts its own settings from what it measures, such as learning how much power a floor needs. |
| **AMCL** | Adaptive Monte Carlo Localization — finds the robot on a finished map by testing many guesses (particles) against the LiDAR. |
| **Behavior tree** | A flowchart of actions and fallbacks that is re-checked constantly. Nav2 uses one to plan, follow, and recover when stuck. |
| **Closed loop** | Control that measures its result and corrects itself. Open loop sends a command and hopes. |
| **COBS** | Consistent Overhead Byte Stuffing — an encoding that removes all zero bytes from data so 0x00 can be used as a frame delimiter. Max overhead: 1 byte per 254 bytes. |
| **Costmap** | A grid that prices how risky each spot is to drive through. Includes live obstacles and a safety margin. |
| **CRC** | Cyclic Redundancy Check — a mathematical checksum that detects data corruption. CRC-16 catches all single/double bit errors and 99.997% of longer bursts. |
| **DDS** | Data Distribution Service — the networking middleware under ROS2. Handles discovery, serialization, and transport of messages between nodes. |
| **Dead reckoning** | Estimating position by integrating motion measurements (wheel rotations). Accurate short-term but drifts over time without external corrections. |
| **Deadband** | A region around zero where small inputs are ignored. Prevents drift from joystick centering inaccuracy. |
| **Differential drive** | A drive system with two independently powered wheels. Steering is achieved by running wheels at different speeds. |
| **DWB** | The Nav2 controller DARO uses. Simulates many possible speeds, scores them, and picks the best, 20 times a second. |
| **EKF** | Extended Kalman Filter — an algorithm that optimally fuses multiple noisy sensor measurements into a single best estimate of the robot's state. |
| **Feedforward** | A prediction of the power a speed needs, applied before any error appears. Feedback then fixes what the prediction missed. |
| **H-bridge** | A circuit that can drive current through a motor in either direction, enabling forward/reverse control. |
| **I2C** | Inter-Integrated Circuit — a two-wire (SDA+SCL) serial bus for connecting sensors. Multiple devices share the bus, addressed individually. |
| **IMU** | Inertial Measurement Unit — typically a 3-axis accelerometer + 3-axis gyroscope. Measures acceleration and rotation rate. |
| **Integral windup** | When a controller keeps storing up correction it cannot use, then releases it all at once. |
| **Lifecycle node** | A ROS2 node that starts in controlled steps (unconfigured → inactive → active), so dependent nodes start in order. |
| **Loop closure** | When SLAM recognizes the robot has returned to a previously visited location, allowing it to correct accumulated drift. |
| **Nav2** | The ROS2 navigation system: localization, route planning, obstacle avoidance and recovery. |
| **NDJSON** | Newline-Delimited JSON — one JSON object per line, used as a simple streaming format. DARO uses tab+CRC instead of newlines. |
| **Occupancy grid** | A 2D grid where each cell stores the probability of being occupied (wall), free (open space), or unknown. The output of SLAM. |
| **Odometry** | The estimation of a robot's position based on motion sensor data (wheel encoders, IMU, visual features, etc.). |
| **Particle filter** | Estimates position by keeping many guesses and favoring those that match the sensors. Can hold several possibilities at once. |
| **PI / PID controller** | Corrects an error using its current size (P), its history (I) and optionally its rate of change (D). |
| **Pose graph** | A graph where nodes are robot positions and edges are constraints (from scan matching, odometry, or loop closures). SLAM optimizes this graph. |
| **PPR** | Pulses Per Revolution — the number of electrical pulses an encoder generates per shaft revolution. Higher = better resolution. |
| **Pub/Sub** | Publish/Subscribe — a messaging pattern where publishers send messages to named topics and subscribers receive them, without either knowing about the other. |
| **PWM** | Pulse Width Modulation — rapidly switching a signal on/off to control average power. The duty cycle (% on-time) determines motor speed. |
| **QoS** | Quality of Service — ROS2 settings that control message delivery guarantees (reliable vs. best-effort, queue depth, etc.). |
| **Quaternion** | A 4-component representation of 3D rotation (x, y, z, w). Avoids gimbal lock. For 2D robots, only the yaw component matters. |
| **Scan matching** | Finding the transformation (translation + rotation) that best aligns two LiDAR scans. The core computation in LiDAR-based SLAM. |
| **SLAM** | Simultaneous Localization And Mapping — building a map while simultaneously tracking the robot's position within that map. |
| **Slew rate** | The maximum rate of change of a signal per unit time. Slew limiting smooths abrupt commands to protect mechanical systems. |
| **Static friction** | The extra force needed to start something moving, higher than what keeps it moving. |
| **Superloop** | A firmware pattern where `loop()` runs continuously and checks timing conditions. Non-blocking — no task can stall the loop. |
| **TF / TF2** | The ROS2 coordinate frame library. Maintains a tree of transforms between frames (map, odom, base_link, laser, etc.) queryable by any node. |
| **ToF** | Time of Flight — measuring distance by timing a laser pulse's round trip. |
| **Topic** | A named message channel in ROS2. Publishers write, subscribers read. Typed (e.g., `sensor_msgs/LaserScan`). |
| **Twist** | A ROS2 message type (`geometry_msgs/Twist`) containing linear velocity (x,y,z) and angular velocity (roll,pitch,yaw). The standard command interface for mobile robots. |
| **URDF** | Unified Robot Description Format — an XML format describing a robot's links (rigid bodies) and joints (connections). Used for visualization and TF. |
| **Watchdog** | A timer that triggers a safety action (usually stop) if not periodically reset. DARO has four (§6). |

---

*This document was written alongside the development of DARO, capturing real bugs encountered, real fixes applied, and real engineering decisions made. Every concept described here was needed to make the robot work.*
