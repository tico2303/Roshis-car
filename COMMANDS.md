# Running DARO Yourself

The few commands that cover most of the work. [LEARNING.md](LEARNING.md) explains the ideas, and [CODEMAP.md](CODEMAP.md) shows where the code is. This page is for doing.

*Checked 1 January 2027. Each section says what was actually tested.*

**Every system follows the same five steps:** start it → check it's alive → look at its data → change something → stop it. Learn that pattern and the commands are just details.

| I want to… | Go to | Can it move the real car? |
|---|---|---|
| Practise safely | [1. Simulator](#1-simulator) | No |
| See what the programs are saying | [2. Looking inside ROS](#2-looking-inside-ros) | Only the `pub` command |
| Start, stop or check the real car | [3. The real car](#3-the-real-car) | **Yes** |
| Build a map | [4. Mapping](#4-mapping) | **Yes**, you drive |
| Drive to a goal by itself | [5. Navigation](#5-navigation) | **Yes** |
| Test a change and put it on the car | [6. Changing code](#6-changing-code) | **Yes**, after the restart |
| Update the ESP32 | [7. ESP32 firmware](#7-esp32-firmware) | **Yes, wheels can spin** |

---

## 1. Simulator

*Runs on your Mac. Tested.* Start here: nothing you do can reach the real car.

```bash
cd ~/Code/Roshis-car/mac
docker compose up -d sim          # start it in the background
docker compose logs -f sim        # watch what it says (Ctrl-C stops watching, not the simulator)
```

Wait about 20 seconds and open <http://127.0.0.1:6080/vnc.html?autoconnect=true&resize=scale>. Click the bottom window, then hold `i` to drive forward, `,` for back, and `j` / `l` to turn.

To run ROS commands, open a terminal *inside* the simulator:

```bash
docker exec -it daro_sim bash
source /opt/ros/jazzy/setup.bash && source /ws/install/setup.bash
```

Stop it from the `mac` folder with `docker compose stop sim`.

**Why `source`?** It tells this terminal where ROS and DARO's programs are. Every new terminal needs it. "ros2: command not found" or "package not found" usually means you skipped it.

---

## 2. Looking inside ROS

*Tested in the simulator; the listing, rate and `echo` commands also on the car.*

DARO is a set of small programs (**nodes**) passing messages on named channels (**topics**). These commands let you listen in.

| Command | Question it answers |
|---|---|
| `ros2 node list` | Which programs are running? |
| `ros2 topic list` | Which channels exist? |
| `ros2 topic info /cmd_vel` | How many programs send and listen here? |
| `ros2 topic hz /scan` | Is data arriving, and how often? |
| `ros2 topic echo --once /odom` | What does one message look like? |
| `ros2 param get /twist_to_drv max_duty` | What setting is this program using right now? |
| `ros2 run tf2_ros tf2_echo odom base_link` | Where does DARO think it is? |

`Ctrl-C` stops the ones that keep running.

**When something doesn't work, follow the data.** Check each link with `hz`, and the first silent one is where to look:

```text
DRIVING:  /cmd_vel_joy ─► /cmd_vel ─► /esp32/tx_json ─► motors
SENSING:  encoders ─► /esp32/rx_json/enc ─► /wheel/joint_states ─► wheel odometry
```

Wheel odometry is `/odom` in the simulator and `/wheel/odom` on the car. `/cmd_vel_joy` only exists on the car once the new `drive_mode` program is installed there.

**Try it (simulator only):** send a speed as if you were Nav2, then as if you were the controller.

```bash
ros2 topic echo --once /drive_mode
ros2 topic pub -r 10 /cmd_vel_nav geometry_msgs/msg/Twist '{linear: {x: 0.2}}'
ros2 topic pub -r 10 /cmd_vel_joy geometry_msgs/msg/Twist '{linear: {x: 0.2}}'
```

Stop each `pub` with `Ctrl-C` before the next. The first prints `manual`. The second does nothing, because you haven't handed control to Nav2. The third drives. You've just watched *command arbitration* work.

---

## 3. The real car

*Login, status, logs and the ROS settings were tested on the Pi. `stop`, `start`, `restart` and `poweroff` were not run.*

**Log in from your Mac:**

```bash
ssh -t -o RemoteCommand=none DaroPi.local
```

Plain `ssh DaroPi.local` logs straight out again, because your SSH settings tell it to run one `cd` and finish.

**Driving starts by itself when the Pi boots**, as a background service called `daro`. Linux's service manager, `systemctl`, controls it:

```bash
systemctl status daro             # is it running? (q to leave)
journalctl -u daro -f             # its live log (Ctrl-C stops watching)
sudo systemctl stop daro          # stop driving
sudo systemctl start daro         # start it again
sudo systemctl restart daro       # needed after changing code or settings
sudo poweroff                     # shut down before disconnecting the batteries
```

**Before any `ros2` command on the Pi, paste this into the terminal:**

```bash
cd ~/Code/Roshis-car/pi/daro_ros2_ws && source install/setup.bash
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
unset ROS_DOMAIN_ID ROS_STATIC_PEERS CYCLONEDDS_URI
```

**Why:** ROS programs only see each other when they use the same network settings, like radios on the same channel. Your login uses different ones from the service, so without this `ros2 node list` comes back **empty even while DARO is driving**. With it, you should see `/twist_to_drv`, `/joy_node` and others.

---

## 4. Mapping

*The view and save commands have been used or tested. This exact start sequence has not been run on the car.*

On the Pi, after the paste from section 3:

```bash
sudo systemctl stop daro                     # mapping starts its own copy of the driving programs
ros2 launch daro_slam slam.launch.py         # leave this running
```

On your Mac, watch the map being built:

```bash
~/Code/Roshis-car/mac/live_map.sh
```

Drive slowly, turn gently, and finish where you started. Then, in a **second** Pi terminal (log in and paste again), save **before** you stop mapping:

```bash
mkdir -p ~/maps
ros2 run nav2_map_server map_saver_cli -f ~/maps/my_map
```

Press `Ctrl-C` in the mapping terminal and run `sudo systemctl start daro` to go back to normal driving.

- **Why stop the service?** Two copies would fight over the ESP32's cable.
- **Keep maps out of the project folder.** The GitHub repo is public, and a map is your home's floor plan.
- **Known problem:** this command still works out heading from the wheels alone, which smeared an earlier map. The gyro fix is only in `~/daro-mapping` on the Pi so far.

---

## 5. Navigation

*Not ready for the floor yet, and not tested here.* See the known gaps in [LEARNING.md §13](LEARNING.md#13-navigation-with-nav2).

The pattern is the same as mapping: stop the service, launch, then start the service again when you're done.

```bash
sudo systemctl stop daro
ros2 launch daro_nav nav.launch.py map:=/home/pi/maps/my_map.yaml
ros2 lifecycle get /amcl          # in a second terminal: should say "active [3]"
```

Keep the wheels off the ground and a hand on the motor switch until the gaps are closed.

---

## 6. Changing code

*The tests were run. The Pi steps were not.*

**Test on your Mac first** (takes under a second):

```bash
cd ~/Code/Roshis-car/pi/daro_ros2_ws/src/daro_actuation
python3 -m pytest -q test/test_drive_mode.py test/test_wheel_speed_control.py
```

On 1 January 2027 this gave 83 passed and **1 failed**: a slow-speed overshoot check, after the power limit was raised. Name the files as shown; plain `pytest` also picks up style checks that need ROS.

**Then try it in the simulator.** It rebuilds when it starts, so `docker compose restart sim` picks up your change.

**Then put it on the car.** Once the change is committed and pushed, on the Pi:

```bash
cd ~/Code/Roshis-car
git status                        # look for edits made directly on the Pi first
git pull
cd pi/daro_ros2_ws
colcon build --symlink-install    # turn the source into runnable ROS packages
sudo systemctl restart daro       # the running programs keep the old code until this
```

**Forgetting the restart is the classic mistake:** the files are new, but the running programs aren't.

---

## 7. ESP32 firmware

*Build and host test were run. Upload was not.*

On your Mac:

```bash
cd ~/Code/Roshis-car/esp32
pio run -e main                   # build only; safe at any time
bash test/host/run.sh             # test the IMU fault handling without a board (about 45 s)
```

To upload, plug the ESP32 into your Mac. **Switch motor power off first:** a wheel spins while the ESP32 is being flashed.

```bash
pio run -e main -t upload
```

`pio device monitor` shows mostly unreadable text with this firmware. That's normal: messages are packed for the Pi, not for people. To read them, use `ros2 topic echo /esp32/rx_json/all` on the Pi.

---

## A first practice session

About 20 minutes, all in the simulator:

1. Start it, open the browser view and drive around.
2. Run `ros2 node list`. For each name, say whether it senses, estimates, decides or acts.
3. Run `ros2 topic hz /scan`, then `ros2 topic echo --once /scan`. What do the numbers mean?
4. Do the `/cmd_vel_nav` and `/cmd_vel_joy` experiment from section 2.
5. Run `rqt_graph` to see every program and channel as a picture. It opens in the browser view:
   `DISPLAY=:1 rqt_graph`
6. Save the map with the command from section 4, then stop the simulator.
