# AGENTS.md
This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Project Overview

DARO (Roshi's Car) is a multi-platform robotics project with three layers:
- **ESP32 firmware** (C++/Arduino) - motor control, sensors, actuators
- **Raspberry Pi middleware** (Python/ROS2 Jazzy) - serial bridge, input handling, sensor processing
- **macOS dev environment** (Docker) - remote ROS2 monitoring

The ESP32 communicates with the Pi over serial using a newline-delimited JSON (NDJSON) protocol. The Pi runs ROS2 nodes that bridge serial messages to ROS topics.

## How to Work: Teach as You Build

This repo has two equal goals:
1. **Build DARO**, a working autonomous robot.
2. **Teach the owner** the engineering, design and development of systems like it.

Every piece of work should serve both. A feature that works but that the owner can't explain is half done, and so is a good explanation of something that doesn't work. Treat them as an apprentice at your side: show what you are doing, how, and why, while you do it.

Cover all three skills:
- **Engineering:** the physics, math, measurements and failure cases behind a choice, and how you know it works.
- **Design:** the requirements, the options and trade-offs, and where the boundaries between parts go.
- **Development:** how the code is organized, tested, debugged and brought safely from simulation to the car.

**Before writing code**
- Say what problem is being solved and what the robot does today because of it.
- Show where the change sits in the system: sense → estimate → decide → act, what feeds it, and what depends on it. Use a small diagram when data flow changes.
- Give the approach, the main alternative, and why you didn't choose it. When a design choice is a real judgment call, lay out the trade-offs and let the owner decide.

**While building**
- Work in small steps. Explain each one as it happens, not only in a summary at the end.
- Name the concept or principle used (e.g. feedback control, command arbitration, fail-safe) and explain it intuitively, using this feature as the example.
- Point to the file and the few lines that matter, and say what they do.
- For a bug, walk through the symptom, the suspects, the evidence that ruled each in or out, and the cause. Include wrong turns.

**When testing**
- Let them see it. Before a test, say what it checks and what result you expect. Afterwards, show the real output and what it means, including failures.
- For behavior that moves the robot, run the simulation where they can watch it (Gazebo and RViz in the browser, see `mac/`). Tell them when to look and what to look for. If it can't be shown live, share a plot, screenshot or recording.
- Say what the test does not prove. Passing in simulation is not the same as working on the car.
- Showing a test never replaces asking before the real car moves.

**Teach the commands**
- The owner wants to run these systems without help. When you start, check, test or stop something, show the basic command, say what it does, and what a healthy result looks like.
- Stick to the few commands that make up the everyday workflow. Leave out complex one-liners and your own diagnostic scripts unless asked.
- When it is safe, let them run it themselves. Say first whether a command can move the real car.
- Keep `COMMANDS.md` current: if a workflow changes, update its section, and say what you actually tested.

**Show where it lives**
- Whenever you explain, fix, change or add a behavior, name the file that holds it and the function or setting to look for. Link the file so the owner can open it.
- Separate the rule (the code that decides), its numbers (usually a YAML file) and the test that proves it. For a change, give the old and new behavior or value. For example:

  | Policy | Where | Before → after | Proven by |
  |---|---|---|---|
  | Who may drive | `drive_mode.py`, `DriveMode`; settings in `drive_mode.yaml` | Last message won → controller or Nav2, never both | `test_drive_mode.py` |

- The owner needs to know where to look, not every detail. Point to the few places that matter.
- If the same fact lives in several files, or a setting looks important but is unused, say so.
- Keep `CODEMAP.md` current when a rule moves, is added or is removed.

**When finished**
- Recap what changed, how it fits into the whole system, and the one idea worth remembering.
- Suggest something they can try or change themselves to see the concept in action.
- Update `LEARNING.md` if the change alters how something works, and add notable bugs to its worked examples.

Keep explanations short and in plain language, and define new terms the first time. Explain the decisions, not every command.

## Build & Run Commands

### ESP32 (PlatformIO)

```bash
cd esp32
pio run -e main                    # Build main firmware
pio run -e main -t upload          # Build and upload to board
pio device monitor                 # Serial monitor (115200 baud)
pio run -e test_<name> -t upload   # Build and upload a specific test
```

Test environments: `test_led`, `test_tof`, `test_drive_all`, `test_drive_arcade`, `test_drive_protocol`, `test_multi_sensor_i2cbus`, `test_motor_encoder`, `test_motor_drivebase`, `test_drivebase_protocol`

### ROS2 (Raspberry Pi)

```bash
cd pi/daro_ros2_ws
colcon build --symlink-install
source install/setup.bash
ros2 launch daro_bringup daro.launch.py esp_port:=/dev/ttyUSB0
```

Individual launch files: `esp32_bridge.launch.py`, `manual_drive.launch.py`, `tof_test.launch.py`

### Python App (Raspberry Pi)

```bash
cd pi
python app/runners/xbox_to_esp32.py
```

Configuration via environment variables in `pi/app/config.py` (e.g., `SERIAL_PORT`, `SERIAL_BAUD`).

### macOS ROS2 Listener

```bash
cd mac
docker compose up -d
docker exec -it ros_listener bash
source /opt/ros/jazzy/setup.bash
ros2 topic list
```

## Architecture

### Data Flow

```
Xbox Controller -> Pi (ROS2 joy) -> twist_to_drv_node -> ndjson_bridge -> Serial -> ESP32
ESP32 sensors -> Serial -> ndjson_bridge -> ROS2 topics -> Pi nodes
```
Note we will be moving towards a fully autonomus implementation, only using the Xbox controller for testing or debugging.

### ESP32 Firmware (`esp32/`)

- `src/main.cpp` - Entry point; initializes drivetrain, protocol, I2C bus, sensors, bumper; runs the main polling loop with 500ms drive timeout failsafe
- `lib/core/robot_config.h` - **All GPIO pin assignments and hardware config live here**. Centralized so test environments work without code changes
- `lib/protocol/` - NDJSON serial protocol. Message types: `hello`, `ping/pong`, `drv` (throttle/steering), `feed`, `tof`, `sensor_*`, `err`
- `lib/drive/drivetrain.h` - Arcade drive (throttle + steering) for L9110 motor drivers
- `lib/drive/motor.h` - Newer motor class for DRV8871 drivers with encoder feedback
- `lib/io/i2c_bus.h` - I2C bus abstraction with recovery
- `lib/sensors/tof/tof_manager.h` - VL53L0X time-of-flight sensor array manager
- `lib/io/feeder.h` - Servo-based feeder control
- `lib/io/led_controller.h` - WS2812 LED ring (32 LEDs, FastLED)

Tests are standalone programs in `src/test/` selected via PlatformIO build environments (not a unit test framework).

### ROS2 Packages (`pi/daro_ros2_ws/src/`)

- `daro_ndjson_bridge` - Bridges ESP32 serial to ROS2 topics. Publishes to `/esp32/rx_json/<type>`, subscribes to `/esp32/tx_json`
- `daro_actuation` - `twist_to_drv_node`: converts Twist messages to drive commands
- `daro_inputs` - `joy_buttons_node`: maps game controller buttons to actions
- `daro_sensors` - `tof_to_range_node`: converts ToF data to ROS Range messages
- `daro_bringup` - Launch files and YAML config in `config/`

All ROS2 packages use `ament_python` build type.

### Python App (`pi/app/`)

Legacy (pre-ROS2) control layer with direct serial communication. Key modules:
- `protocol/ndjson_serial.py` - Serial protocol implementation
- `drive/` - Xbox controller to drive mapping with exponential curves and slew limiting
- `speech/` - Ollama LLM integration and Piper TTS

## Key Conventions

- **Pin changes**: Always update `esp32/lib/core/robot_config.h` - never hardcode GPIO pins elsewhere
- **Protocol messages**: JSON with `"type"` field. Drive: `{"type":"drv","thr":-100..100,"str":-100..100}`Drive2: `{"type":"drv2","left":-1..1,"right":-1..1}`. The encoders send a Encoder message: `{"type":"enc","seq":13,"t_ms":2,"left":{"dt":35,"tot":2792,"rad_s":16.65996},"right":{"dt":0,"tot":0,"rad_s":0}}`
- **Serial baud**: 115200 everywhere
- **ROS2 domain**: `ROS_DOMAIN_ID=27` with static peer discovery to `192.168.7.74` (Pi IP)
- **Drive values**: Throttle and steering range from -100 to 100
- **Motor drivers**: L9110 (legacy drivetrain in main.cpp), migrating to DRV8871 (newer motor.h with encoders)
