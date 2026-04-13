# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Project Overview

Navi is an autonomous differential-drive robot. The system has two sides:
- **Arduino Uno R4 Minima** — handles motors, sensors, and serial communication with the Pi
- **Raspberry Pi 5** — runs ROS2 Jazzy + Nav2 for autonomous navigation

## Hardware

| Component       | Detail                                              |
|-----------------|-----------------------------------------------------|
| MCU             | Arduino Uno R4 Minima — USB CDC on /dev/ttyACM0    |
| LIDAR           | RPLidar A1 — USB on /dev/ttyUSB0                   |
| IMU             | BNO055 — Arduino I2C, SDA=A4 SCL=A5, addr 0x28     |
| Motor drivers   | BTS7960 x2, wired to Arduino GPIO                   |
| I/O expander    | MCP23017 at I2C addr 0x27 — ultrasonic TRIG pins   |
| Ultrasonic      | 4x sensors (front/left/right/back)                  |
| Joystick        | Analog on A0/A1                                     |
| Wheel encoders  | None — odometry from rf2o laser scan matching       |

Robot footprint: 0.838 m wide (33 in) × 0.914 m deep (36 in) × 1.067 m tall (42 in)
LIDAR height: 0.483 m (19 in) — mounted at front of robot (x = +0.457 m from centre)
Wheels at front — robot pivots around front axle when turning.

## Arduino

### Active Sketch

```
production/arduino/navi_uno/
  navi_uno.ino           — original code, DO NOT MODIFY
  navi_integration.ino   — navi_comm additions only, no original code
```

The sketch at `production/arduino/navi_comm/` is the old framework — **not used**.

### Build & Flash

```bash
SKETCH="/home/navi/navi_ws/production/arduino/navi_uno"

# Compile
arduino-cli compile --fqbn arduino:renesas_uno:minima "$SKETCH"

# Upload
arduino-cli upload --fqbn arduino:renesas_uno:minima --port /dev/ttyACM0 "$SKETCH"
```

Required libraries: `Adafruit MCP23017 Arduino Library`, `Adafruit BNO055`, `Adafruit Unified Sensor`

### What the Arduino Does

**navi_uno.ino (original, unchanged):**
- Reads joystick (A0/A1) → drives BTS7960 motors with ramping
- Reads 4 ultrasonic sensors via MCP23017 every 60 ms
- Safety stop: cuts motors if obstacle within 20 cm in direction of travel
- Debug output every 120 ms: `F:xx L:xx R:xx B:xx | L:xx R:xx` (ignored by Pi)

**navi_integration.ino (additions):**
- BNO055 IMU → sends `DAT,SEQ,IMU,ax,ay,az,gx,gy,gz,qw,qx,qy,qz` at 20 Hz
- Ultrasonic → sends `DAT,SEQ,ULTRA,front,left,right,back` at 5 Hz
- Heartbeat → sends `HBT,SEQ,,uptime_ms` at 1 Hz
- Parses incoming `CMD/DRIVE,left_pwm,right_pwm` → autonomous motor override
- Parses incoming `CMD/STOP` → kills motors, returns to joystick
- Parses incoming `CMD/PING` → replies with ACK
- Autonomous mode times out in 500 ms if Pi goes silent → joystick takes back over
- In autonomous mode: still applies ultrasonic safety stops

### Wire Protocol

Every message is one newline-terminated ASCII line:
```
TYPE,SEQ,SENSOR_ID,DATA...\n
```
- `TYPE`: `HBT` | `DAT` | `CMD` | `ACK` | `ERR`
- `SEQ`: 3-digit zero-padded 000–999, wraps
- `SENSOR_ID`: `IMU`, `ULTRA`, or empty
- `DATA`: comma-separated fields

IMU payload field order: `ax, ay, az, gx, gy, gz, qw, qx, qy, qz`
Gyro is converted from deg/s → rad/s on the Arduino before sending.

## ROS2 Workspace

```
~/ros2_ws/src/
  navi_robot/          — URDF, Nav2 config, launch files, Python nodes
  navi_imu_bridge/     — Serial bridge node (IMU + cmd_vel)
  rf2o_laser_odometry/ — Laser odometry
  rplidar_ros/         — LIDAR driver
```

### Key Executables

| Command                                    | What it does                            |
|--------------------------------------------|-----------------------------------------|
| `ros2 launch navi_robot navi_nav2.launch.py`      | Full autonomous stack          |
| `ros2 launch navi_robot carry_test.launch.py`     | Minimal stack for carry test   |
| `ros2 run navi_robot carry_test`                  | Interactive carry test guide   |
| `ros2 run navi_robot terminal_commander`          | Send robot to named locations  |
| `ros2 run navi_imu_bridge serial_bridge`          | Serial bridge (launched automatically) |

### Build

```bash
cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-select navi_robot navi_imu_bridge
source install/setup.bash
```

## TF Tree

**Full autonomous stack:**
```
map → odom              (AMCL)
odom → base_link        (robot_localization EKF: rf2o + BNO055)
base_link → laser       (robot_state_publisher / URDF)
base_link → imu_link    (robot_state_publisher / URDF)
```

**Carry test (no EKF):**
```
map → odom              (AMCL)
odom → base_link        (rf2o directly, publish_tf=True)
base_link → laser       (robot_state_publisher / URDF)
```

## Data Flow (Autonomous)

```
Arduino BNO055 → serial → serial_bridge → /imu/data ──→ EKF ──→ /odometry/filtered
                                                               └→ odom→base_link TF
LIDAR → /scan → rf2o → /odom_rf2o ──────────────────→ EKF
              → AMCL → map→odom TF
Nav2 → /cmd_vel_smoothed → collision_monitor → /cmd_vel → serial_bridge
     → Arduino DRIVE cmd → BTS7960 → motors
```

## Key Config Files

```
navi_robot/config/
  locations.yaml          Named locations — MUST be populated via carry_test
                          After editing, rebuild: colcon build --packages-select navi_robot
  nav2_params.yaml        Full Nav2 config (AMCL, costmaps, planner, controller...)
  ekf.yaml                robot_localization EKF (rf2o + IMU fusion)
  carry_test_params.yaml  Minimal Nav2 for carry test (no controller)
```

### locations.yaml

Coordinates are in the map frame matching `/home/navi/my_map.yaml`.
To find real coordinates: run carry_test, walk to each spot, press Enter to record.
To manually find coordinates: `ros2 topic echo /amcl_pose --once`

Format:
```yaml
locations:
  dock:
    x: 0.0
    y: 0.0
    yaw: 0.0   # radians: 0=+x, 1.5708=+y, 3.1416=-x
```

## Run & Test

### Arduino Test (first-time verification)

```bash
cd ~/navi_ws/production/pythonFiles

# Safe bench test (no motors move)
python3 test_uno.py --no-drive

# Full test (motors run for 2 s)
python3 test_uno.py
```

Tests: heartbeat, IMU data, ultrasonic data, PING/ACK, DRIVE/STOP.

### Carry Test (first-time localization + location setup)

```bash
# Terminal 1
ros2 launch navi_robot carry_test.launch.py

# Terminal 2
ros2 run navi_robot carry_test
```

Follow the guided steps. At the end, locations.yaml is saved.
Then rebuild: `colcon build --packages-select navi_robot`

### Full Autonomous Navigation

```bash
# Terminal 1 — launch everything
ros2 launch navi_robot navi_nav2.launch.py

# Terminal 2 — send goals (after robot has localized)
ros2 run navi_robot terminal_commander
```

On startup the robot oscillates left/right until AMCL locks on (~30-60 s),
then stops and waits for commands. Last pose is saved to `~/.ros/navi_last_pose.yaml`
and reloaded on next boot for faster convergence.

## Startup Localizer Behaviour

On every boot (launched automatically by navi_nav2.launch.py):
1. Waits 2 s for AMCL to initialise
2. Loads last saved pose from `~/.ros/navi_last_pose.yaml` (if exists) → publishes to /initialpose
3. Calls /reinitialize_global_localization (scatters particles across whole map)
4. Oscillates robot ±0.3 rad/s, 2 s per half-swing
5. Stops when position uncertainty < 0.3 m AND yaw uncertainty < 0.25 rad
6. Saves pose every 2 s during operation

## Python Package Layout

```
production/pythonFiles/navi_comm/
  protocol.py          Message dataclass, encode_message(), decode_message()
  serial_manager.py    SerialManager — threaded RX/TX, send(msg), recv()
  message_router.py    MessageRouter — register(type, cb), spin()
  message_builder.py   build_ping(), build_drive(), build_stop(), build_config()
  constants.py         MSG_*, SENSOR_*, CMD_* strings — keep in sync with Arduino
  sensors/
    imu.py             parse_imu(msg) → ImuReading
                       Payload: ax,ay,az,gx,gy,gz,qw,qx,qy,qz
```

## Nav2 Parameters — Key Values

| Parameter          | Value          | Reason                              |
|--------------------|----------------|-------------------------------------|
| max velocity       | 0.3 m/s        | Conservative — no wheel encoders    |
| footprint          | 0.838 × 0.914 m| Actual robot dimensions             |
| inflation radius   | 0.6 m          | Wide clearance for large robot      |
| AMCL particles     | 500–2000       | Standard indoor range               |
| controller         | RegulatedPurePursuitController | Smooth paths        |

## LIDAR (ROS2)

LIDAR runs independently of Arduino, direct USB to Pi.

```bash
# Quick scan test (no ROS2)
~/rplidar_sdk/output/Linux/Release/ultra_simple --channel --serial /dev/ttyUSB0 115200
```

Map file: `/home/navi/my_map.yaml` + `/home/navi/my_map.pgm`
Map was built with slam_toolbox in a previous session. Mapping stage is complete.

## Session Notes

Full session notes: `production/SESSION_2026_04_04.txt`
Run instructions:   `production/HOW_TO_RUN.txt`

## Status (as of 2026-04-04)

- [x] Arduino sketch with navi_comm protocol integration
- [x] ROS2 Nav2 full stack configured
- [x] Serial bridge (IMU + cmd_vel)
- [x] Startup localizer (autonomous initial pose)
- [x] Terminal commander (named location navigation)
- [x] Carry test (first-time localization setup)
- [x] Arduino test script
- [ ] locations.yaml — needs carry_test to populate with real coords
- [ ] Full end-to-end autonomous navigation test on real robot
