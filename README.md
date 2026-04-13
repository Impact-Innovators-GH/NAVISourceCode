# Navi — Autonomous Navigation Robot

MIT Create Challenge — Raspberry Pi 5 + ROS2 Jazzy + Nav2

---

## Quick Start (for competition staff)

> This assumes the robot has already been mapped and the carry test has been run.
> If starting from scratch, read **Section 2** first.

```bash
cd ~/navi_ws
./start_navi.sh
```

Select **option 1** (Full autonomous navigation). The robot will:

1. Start all sensors (LIDAR, laser odometry, serial bridge)
2. Spin slowly left and right while AMCL localizes (~30–90 seconds)
3. Stop once localized — Nav2 is ready
4. Switch to tmux window **1 (commander)** and type a location name to send the robot there

**tmux window switching: `Ctrl+B` then a number (0, 1, 2)**

---

## Contents

1. [Software Architecture](#1-software-architecture)
2. [One-Time Setup](#2-one-time-setup)
3. [Make a Map](#3-make-a-map)
4. [Test the Arduino](#4-test-the-arduino)
5. [Carry Test — First-Time Location Setup](#5-carry-test--first-time-location-setup)
6. [Full Autonomous Navigation](#6-full-autonomous-navigation)
7. [Adding or Changing Locations](#7-adding-or-changing-locations)
8. [Startup Script Reference](#8-startup-script-reference)
9. [File Locations](#9-file-locations)
10. [Troubleshooting](#10-troubleshooting)

---

## 1. Software Architecture

```
LIDAR ──→ /scan ──→ rf2o ──→ /odom_rf2o ──→ EKF ──→ /odometry/filtered
                └──→ AMCL ──→ map→odom TF

Arduino ──serial──→ serial_bridge ──→ /imu/data ──→ EKF

Nav2: planner + controller → /cmd_vel → serial_bridge → Arduino DRIVE → motors

startup_localizer: oscillates robot until AMCL converges
terminal_commander: send robot to named locations
```

**TF tree (full autonomous stack):**
```
map → odom              (AMCL)
odom → base_link        (robot_localization EKF: rf2o + IMU)
base_link → laser       (URDF)
base_link → imu_link    (URDF)
```

**ROS2 packages:**

| Package               | Location                                    | Purpose                                |
|-----------------------|---------------------------------------------|----------------------------------------|
| `navi_robot`          | `~/ros2_ws/src/navi_robot/`                 | Nav2 config, launch files, Python nodes |
| `navi_imu_bridge`     | `~/ros2_ws/src/navi_imu_bridge/`            | Serial bridge — Arduino ↔ ROS2 topics  |
| `nav_serial_bridge`   | `~/navi_ws/src/nav_serial_bridge/`          | cmd_vel → Arduino DRIVE commands       |
| `rf2o_laser_odometry` | `~/ros2_ws/src/rf2o_laser_odometry/`        | Laser scan matching → odometry         |
| `rplidar_ros`         | `~/ros2_ws/src/rplidar_ros/`                | LIDAR driver                           |

---

## 2. One-Time Setup

> Do this section once. If the workspace is already built, skip to Section 3.

### 2.1 Verify ROS2 is installed

```bash
echo $ROS_DISTRO
# Should print: jazzy
```

### 2.2 Build the ROS2 workspace

```bash
source /opt/ros/jazzy/setup.bash
cd ~/ros2_ws
colcon build
source install/setup.bash
```

To rebuild only the main packages (faster):

```bash
colcon build --packages-select navi_robot navi_imu_bridge
```

### 2.3 Add workspace to shell profile (so every terminal is pre-sourced)

```bash
echo "source /opt/ros/jazzy/setup.bash" >> ~/.bashrc
echo "source ~/ros2_ws/install/setup.bash" >> ~/.bashrc
source ~/.bashrc
```

### 2.4 Install Arduino board core and libraries

```bash
arduino-cli core install arduino:renesas_uno

arduino-cli lib install \
  "Adafruit MCP23017 Arduino Library" \
  "Adafruit BNO055" \
  "Adafruit Unified Sensor" \
  "Adafruit BusIO"
```

### 2.5 Serial port permissions

```bash
sudo usermod -aG dialout $USER
# Log out and back in for this to take effect
```

---

## 3. Make a Map

> Skip this if a map already exists at `/home/navi/my_map.yaml`.
> The map has already been built. Only redo this if you are in a new environment.

Drive the robot around the space using the joystick while slam_toolbox builds a map from the LIDAR scans.

**Using the startup script:**

```bash
./start_navi.sh map
```

This opens 5 tmux windows (LIDAR, URDF, rf2o, slam_toolbox, save instructions).

**Manually (5 terminals):**

```bash
# Terminal 1 — LIDAR
ros2 launch rplidar_ros rplidar_a1_launch.py

# Terminal 2 — Robot description
ros2 run robot_state_publisher robot_state_publisher \
  --ros-args -p robot_description:="$(xacro ~/ros2_ws/src/navi_robot/urdf/navi.urdf.xacro)"

# Terminal 3 — Laser odometry
ros2 run rf2o_laser_odometry rf2o_laser_odometry_node \
  --ros-args -p laser_scan_topic:=/scan -p odom_topic:=/odom_rf2o \
  -p publish_tf:=true -p base_frame_id:=base_link -p odom_frame_id:=odom -p freq:=20.0

# Terminal 4 — slam_toolbox
ros2 launch slam_toolbox online_async_launch.py use_sim_time:=false

# Terminal 5 — Visualize (optional but recommended)
rviz2
# Add: /map (Map), /scan (LaserScan), TF
```

**Mapping tips:**
- Drive slowly (~0.2 m/s or slower)
- Cover all walls, doorways, and areas the robot will navigate
- Make complete loops — start and end at the same point
- More coverage = better map

**Save the map** when it looks complete:

```bash
ros2 run nav2_map_server map_saver_cli -f /home/navi/my_map
# Creates: /home/navi/my_map.yaml and /home/navi/my_map.pgm
```

After saving, `Ctrl+C` all 5 terminals and proceed to Section 4.

---

## 4. Test the Arduino

Run this after flashing the Arduino or any time you want to verify the Arduino and Pi are communicating.

### 4.1 Flash the Arduino

**Using the startup script:**

```bash
./start_navi.sh flash
```

**Manually:**

```bash
SKETCH="/home/navi/navi_ws/production/arduino/navi_uno"

arduino-cli compile --fqbn arduino:renesas_uno:minima "$SKETCH"
arduino-cli upload --fqbn arduino:renesas_uno:minima --port /dev/ttyACM0 "$SKETCH"
```

After flashing, the Arduino prints `READY` on startup over serial.

### 4.2 Run the Arduino test

**Using the startup script:**

```bash
./start_navi.sh arduino        # bench test — safe, no motors
./start_navi.sh arduino-full   # full test — motors run for 2 seconds
```

**Manually:**

```bash
cd ~/navi_ws/production/pythonFiles

python3 test_uno.py --no-drive   # safe bench test
python3 test_uno.py              # full test (motors run — clear area first)
```

**Expected output:**

```
Step 1 — Startup
  ✓ Heartbeat received
  ✓ Ultrasonic data received
Step 2 — PING → ACK
  ✓ ACK received
Step 3 — DRIVE → ACK   (full test only)
  ✓ DRIVE ACK received  (motors run for 2 s)
Step 4 — STOP → ACK    (full test only)
  ✓ STOP ACK received
Summary
  ✓ All tests passed
```

All green = Arduino is ready. Any red = check wiring / serial port.

### 4.3 Arduino wire protocol reference

Every message is one newline-terminated ASCII line:

```
TYPE,SEQ,SENSOR_ID,DATA...\n

Types:
  HBT   — heartbeat (1 Hz):       HBT,001,,12345
  DAT   — sensor data:            DAT,002,ULTRA,45,30,50,999
  CMD   — command to Arduino:     CMD,003,,DRIVE,10,-10
  ACK   — acknowledge reply:      ACK,004,,003
  ERR   — error response

DRIVE format:  CMD,SEQ,,DRIVE,left_pwm,right_pwm
  PWM range: -20 to +20
  Resend DRIVE every 300 ms — Arduino times out and stops if silent for 500 ms
```

---

## 5. Carry Test — First-Time Location Setup

Run this after mapping (Section 3). You carry the Pi + LIDAR around the mapped space to:

1. Verify AMCL localization works in the real environment
2. Record real map coordinates for all named locations

### 5.1 Launch

**Using the startup script:**

```bash
./start_navi.sh carry
```

**Manually (2 terminals):**

```bash
# Terminal 1 — minimal Nav2 stack
ros2 launch navi_robot carry_test.launch.py

# Wait for: [lifecycle_manager_localization]: Managed nodes are active
# Then:

# Terminal 2 — interactive guide
ros2 run navi_robot carry_test
```

### 5.2 The five steps

**Step 1 — LIDAR check**  
The script waits up to 10 seconds for LIDAR scans. Should pass immediately.

**Step 2 — Odometry check**  
Waits for rf2o to start tracking. Move the LIDAR slightly if it takes a while.

**Step 3 — Global localization**  
Press Enter to start. Walk around the environment — along walls, around corners, through doorways. The more variety the faster convergence.

The script shows live status:
```
Position: (+1.23, -0.45) m   Uncertainty: ±0.42 m   Quality: Fair
```
Stops automatically when uncertainty drops below 0.30 m (Quality: Good).  
Usually takes 30–90 seconds. Press `Ctrl+C` to move on early if needed.

**Step 4 — Confirm localization**  
Script continues for 15 more seconds. Keep walking. At the end:  
`Does the position on the map look correct? (y/n)` — type `y` to continue.  
Open RViz2 in a third terminal to visually verify if needed.

**Step 5 — Record locations**  
For each location:
1. Walk to the spot
2. Stand still
3. Press Enter
4. Type a name (e.g. `dock`, `kitchen`, `room_a`)

Type `done` when all locations are recorded. The script then tests path planning between every pair and shows estimated travel times.

Locations are saved to `~/ros2_ws/src/navi_robot/config/locations.yaml`.

### 5.3 Rebuild after carry test

**Important:** After the carry test saves new locations, rebuild to install them:

```bash
cd ~/ros2_ws
colcon build --packages-select navi_robot
source install/setup.bash
```

### 5.4 Verify locations.yaml

```bash
cat ~/ros2_ws/src/navi_robot/config/locations.yaml
```

Should show your location names with real `x`/`y`/`yaw` values. If any show `0.0` for everything, re-run the carry test — localization was not good when those were recorded.

---

## 6. Full Autonomous Navigation

**Prerequisites:**
- Arduino flashed and tested (Section 4)
- Map exists at `/home/navi/my_map.yaml` (Section 3)
- Carry test done and navi_robot rebuilt with real locations (Section 5)

### 6.1 Launch everything

**Using the startup script:**

```bash
./start_navi.sh full
```

**Manually:**

```bash
# Terminal 1 — full autonomous stack
ros2 launch navi_robot navi_nav2.launch.py
```

What starts:
- `robot_state_publisher` — URDF → TF frames
- `rplidar` — LIDAR → `/scan`
- `rf2o_laser_odometry` — scan matching → `/odom_rf2o`
- `serial_bridge` — Arduino serial ↔ `/imu/data`, `/cmd_vel` → Arduino
- `ekf_node` — fuses rf2o + IMU → `/odometry/filtered`
- `startup_localizer` — automatic initial pose + oscillation
- Nav2 full stack — map_server, AMCL, planner, controller, collision monitor

### 6.2 Startup sequence (automatic)

After launch, the robot runs this automatically — **do not interrupt it:**

1. Waits 2 seconds for AMCL to initialize
2. Loads last saved pose from `~/.ros/navi_last_pose.yaml` (faster on subsequent boots)
3. Calls global localization — AMCL scatters particles across the entire map
4. Robot oscillates left and right (±0.3 rad/s) while AMCL converges
5. Stops when position uncertainty < 0.3 m

**Keep at least 1 m clearance around the robot during startup.**

You will see:
```
[startup_localizer]: Global localisation triggered — spinning to converge…
[startup_localizer]: Localised! pos_std=0.12 m  yaw_std=8.3°
```

First boot (no saved pose): 30–90 seconds  
Subsequent boots (with saved pose): 10–30 seconds

The pose is auto-saved every 2 seconds to `~/.ros/navi_last_pose.yaml`.

### 6.3 Send navigation goals

```bash
# Terminal 2
ros2 run navi_robot terminal_commander
```

Wait for: `Nav2 ready. Known locations: dock, kitchen, room_a ...`

**Commands:**

| Command      | What it does                               |
|--------------|--------------------------------------------|
| `list`       | Show all known locations                   |
| `<name>`     | Send robot to that location (e.g. `dock`)  |
| `cancel`     | Cancel current navigation (robot stops)    |
| `quit`       | Exit terminal commander                    |

**Example session:**

```
navi> list
Known locations: dock, kitchen, room_a

navi> kitchen
Navigating to 'kitchen'...
  3.24 m remaining…
  1.87 m remaining…
  0.43 m remaining…
Arrived at 'kitchen'.

navi> dock
Navigating to 'dock'...
Arrived at 'dock'.
```

### 6.4 Optional — monitor in RViz2

```bash
rviz2
```

Useful topics to add (click **Add → By topic**):

| Topic                      | Type       |
|----------------------------|------------|
| `/map`                     | Map        |
| `/scan`                    | LaserScan  |
| `/amcl_pose`               | Pose       |
| `/particle_cloud`          | PoseArray  |
| `/plan`                    | Path       |
| `/local_costmap/costmap`   | Map        |
| `/global_costmap/costmap`  | Map        |

---

## 7. Adding or Changing Locations

### Edit locations.yaml directly

```bash
nano ~/ros2_ws/src/navi_robot/config/locations.yaml
```

Format:

```yaml
locations:
  dock:
    x: 0.0
    y: 0.0
    yaw: 0.0     # radians: 0=facing +x, 1.5708=facing +y, 3.1416=facing -x

  new_room:
    x: 2.5
    y: -1.2
    yaw: 0.0
```

After editing, rebuild:

```bash
cd ~/ros2_ws && colcon build --packages-select navi_robot
```

### Find coordinates of a specific spot

With the full Nav2 stack running and the robot at the desired location:

```bash
ros2 topic echo /amcl_pose --once
```

Read `position.x`, `position.y`, and convert orientation to yaw:  
`yaw = 2 × arctan2(orientation.z, orientation.w)`

Or use the carry test (Section 5) which does this automatically.

---

## 8. Startup Script Reference

```bash
./start_navi.sh              # interactive menu
./start_navi.sh full         # full autonomous navigation
./start_navi.sh carry        # carry test (first-time location setup)
./start_navi.sh arduino      # Arduino bench test (no motors)
./start_navi.sh arduino-full # Arduino full test (motors run 2s)
./start_navi.sh map          # mapping mode (slam_toolbox)
./start_navi.sh flash        # flash Arduino sketch
```

**tmux controls (used by the startup script):**

| Key                         | Action                      |
|-----------------------------|-----------------------------|
| `Ctrl+B` then `0`           | Switch to window 0          |
| `Ctrl+B` then `1`           | Switch to window 1          |
| `Ctrl+B` then `2`           | Switch to window 2          |
| `Ctrl+B` then `D`           | Detach from tmux session    |
| `tmux attach -t navi`       | Re-attach to session        |
| `tmux kill-session -t navi` | Kill all windows            |

---

## 9. File Locations

```
~/navi_ws/
  start_navi.sh                          ← startup script
  README.md                              ← this file
  production/
    arduino/
      navi_uno/
        navi_uno.ino                     ← original Arduino sketch (DO NOT MODIFY)
        navi_integration.ino             ← navi_comm protocol additions
    pythonFiles/
      test_uno.py                        ← Arduino end-to-end test
      forward_test.py                    ← drive forward test
      navi_comm/                         ← protocol library
        protocol.py
        serial_manager.py
        message_builder.py
        constants.py
        sensors/imu.py
  src/
    nav_serial_bridge/                   ← cmd_vel → Arduino bridge

~/ros2_ws/
  src/
    navi_robot/
      config/
        locations.yaml                   ← named locations (edit or populate via carry_test)
        nav2_params.yaml                 ← Nav2 config (AMCL, costmaps, planner, controller)
        ekf.yaml                         ← robot_localization EKF config
        carry_test_params.yaml           ← minimal params for carry test
      launch/
        navi_nav2.launch.py              ← full autonomous stack
        carry_test.launch.py             ← minimal stack for carry test
      navi_robot/
        carry_test.py                    ← interactive carry test guide
        terminal_commander.py            ← send robot to named locations
        startup_localizer.py             ← autonomous initial pose
        navigator.py                     ← navigation core (used by terminal_commander)
      urdf/
        navi.urdf.xacro                  ← robot description
    navi_imu_bridge/                     ← serial bridge (IMU + cmd_vel)
    rf2o_laser_odometry/                 ← laser scan matching odometry
    rplidar_ros/                         ← LIDAR driver

/home/navi/
  my_map.yaml                            ← map metadata
  my_map.pgm                             ← map image

~/.ros/
  navi_last_pose.yaml                    ← auto-saved pose (written every 2s during operation)
```

---

## 10. Troubleshooting

### Arduino not responding

```
"No such file or directory: /dev/ttyACM0"
```
- Arduino is not plugged in — check USB-C cable
- Check: `dmesg | tail -20` after plugging in

```
"Permission denied: /dev/ttyACM0"
```
- Run: `sudo usermod -aG dialout $USER` then log out and back in

```
"No heartbeat received" in test_uno.py
```
- Arduino may not be flashed — run `./start_navi.sh flash`
- Check raw serial: `screen /dev/ttyACM0 115200` — should see `READY` on startup  
  (Press `Ctrl+A` then `K` to exit screen)

### LIDAR not publishing

```
"No LIDAR scans received"
```
- Check `/dev/ttyUSB0` exists: `ls /dev/ttyUSB*`
- Check permissions: `ls -la /dev/ttyUSB0` (should include `dialout` group)
- Temporary fix: `sudo chmod 666 /dev/ttyUSB0`

### AMCL localization issues

```
Robot thinks it is in the wrong location
```
1. Stop navigation
2. Wait 30 seconds stationary — AMCL often self-corrects
3. If still wrong: `Ctrl+C` the Nav2 launch and restart — the startup localizer will re-run

```
AMCL never converges (uncertainty stays high)
```
- Map may not match the real environment (furniture moved, new walls)
- Remap (Section 3) then redo carry test (Section 5)
- Check scans are publishing: `ros2 topic hz /scan` should be ~10 Hz

### Navigation errors

```
"No path found"
```
- The destination coordinates may be inside a wall on the map
- Re-record that location via carry test (Section 5)

```
"Waited for transform" errors in Nav2 log
```
- A node has not started yet — wait 10–15 more seconds after launch
- Check TF tree: `ros2 run tf2_tools view_frames` (creates a PDF)

### Build errors

```
"package not found" when running ros2 launch/run
```
- Run: `source ~/ros2_ws/install/setup.bash`

```
"colcon build" fails with import errors
```
- Run: `source /opt/ros/jazzy/setup.bash` first, then `colcon build`

### Quick diagnostic commands

```bash
ros2 topic hz /scan                   # LIDAR rate — should be ~10 Hz
ros2 topic echo /amcl_pose --once     # current estimated position
ros2 run tf2_tools view_frames        # dump TF tree to frames.pdf
ros2 node list | grep nav2            # check which Nav2 nodes are running
screen /dev/ttyACM0 115200            # raw Arduino serial (Ctrl+A then K to exit)
```

---

## Normal Workflow Summary

Once everything is set up (mapping done, carry test done, Arduino flashed):

1. Run: `cd ~/navi_ws && ./start_navi.sh full`
2. tmux window 0 — wait for `[startup_localizer]: Localised!` (30–90 seconds)
3. tmux window 1 — type location names to navigate

---

*Last updated: 2026-04-12 | ROS2 Jazzy + Nav2*
