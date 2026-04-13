#!/bin/bash
# Navi robot startup script — sourced by systemd service
# Waits for USB devices then launches the full Nav2 stack.

set -e

# Wait for Arduino (/dev/ttyACM0) — up to 30 seconds
for i in $(seq 1 30); do
    [ -e /dev/ttyACM0 ] && break
    echo "Waiting for Arduino on /dev/ttyACM0 ($i/30)..."
    sleep 1
done
if [ ! -e /dev/ttyACM0 ]; then
    echo "ERROR: Arduino not found at /dev/ttyACM0 after 30 seconds" >&2
    exit 1
fi

# Wait for LIDAR (/dev/ttyUSB0) — up to 30 seconds
for i in $(seq 1 30); do
    [ -e /dev/ttyUSB0 ] && break
    echo "Waiting for LIDAR on /dev/ttyUSB0 ($i/30)..."
    sleep 1
done
if [ ! -e /dev/ttyUSB0 ]; then
    echo "ERROR: LIDAR not found at /dev/ttyUSB0 after 30 seconds" >&2
    exit 1
fi

echo "Hardware found. Sourcing ROS2..."
source /opt/ros/jazzy/setup.bash
source /home/navi/ros2_ws/install/setup.bash

echo "Launching Navi Nav2 stack..."
exec ros2 launch navi_robot navi_nav2.launch.py
