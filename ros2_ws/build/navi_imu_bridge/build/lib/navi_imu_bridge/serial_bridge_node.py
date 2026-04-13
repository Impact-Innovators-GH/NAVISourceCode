"""
serial_bridge_node.py — Combined ROS2 node for all Arduino ↔ Pi serial I/O.

Replaces the standalone imu_bridge node.  A single SerialManager owns
/dev/ttyACM0 so nothing conflicts.

Publishes:
  /imu/data          (sensor_msgs/Imu)       — BNO055 via Arduino

Subscribes:
  /cmd_vel           (geometry_msgs/Twist)   — Nav2 velocity commands

On cmd_vel: converts linear.x / angular.z → differential drive PWM and
sends DRIVE command to Arduino.  A watchdog stops the motors if no cmd_vel
arrives within WATCHDOG_S seconds (catches Nav2 crashes / cable loss).

Differential drive:
  wheel_base = 0.838 m  (33 in robot width)
  max_vel    = 0.5 m/s  → PWM 255

Usage (after colcon build):
  ros2 run navi_imu_bridge serial_bridge --ros-args -p port:=/dev/ttyACM0
"""

from __future__ import annotations

import sys
import os

_PYTHON_FILES = os.path.join(
    os.path.dirname(__file__), "../../../../production/pythonFiles"
)
sys.path.insert(0, os.path.abspath(_PYTHON_FILES))

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu
from geometry_msgs.msg import Twist

from navi_comm.serial_manager import SerialManager
from navi_comm.message_router import MessageRouter
from navi_comm.message_builder import build_drive, build_stop
from navi_comm.sensors.imu import parse_imu
from navi_comm.constants import MSG_DAT, SENSOR_IMU

# BNO055 noise figures
_GYRO_VAR = 1.5e-5
_ACCEL_VAR = 8.0e-4
_ORI_VAR   = 1.0e-4

# Robot kinematics
WHEEL_BASE_M = 0.838   # 33 inches
MAX_VEL_MS   = 0.5     # m/s that maps to PWM 255
MIN_PWM      = 90      # motors don't move below this

# Safety watchdog — stop motors if no cmd_vel received in this time
WATCHDOG_S = 0.5


def _diag3(v: float) -> list[float]:
    return [v, 0.0, 0.0,
            0.0, v, 0.0,
            0.0, 0.0, v]


def _apply_min_pwm(pwm: int) -> int:
    """Clamp non-zero PWM to ±MIN_PWM so motors actually turn."""
    if 0 < pwm < MIN_PWM:
        return MIN_PWM
    if -MIN_PWM < pwm < 0:
        return -MIN_PWM
    return pwm


def _twist_to_pwm(linear_x: float, angular_z: float) -> tuple[int, int]:
    """Convert Twist to signed PWM values [-255, 255]."""
    v_left  = linear_x - angular_z * (WHEEL_BASE_M / 2.0)
    v_right = linear_x + angular_z * (WHEEL_BASE_M / 2.0)
    scale = 255.0 / MAX_VEL_MS
    left_pwm  = _apply_min_pwm(int(max(-255.0, min(255.0, v_left  * scale))))
    right_pwm = _apply_min_pwm(int(max(-255.0, min(255.0, v_right * scale))))
    return left_pwm, right_pwm


class SerialBridgeNode(Node):
    def __init__(self) -> None:
        super().__init__("serial_bridge")

        self.declare_parameter("port", "/dev/ttyACM0")
        port = self.get_parameter("port").get_parameter_value().string_value

        self._tx_seq = 0

        # ── Serial connection ──────────────────────────────────────────
        self._mgr = SerialManager(port)
        self._mgr.open()
        self.get_logger().info(f"Opened serial port {port}")

        self._router = MessageRouter(self._mgr)
        self._router.register(MSG_DAT, self._on_dat)
        self._poll_timer = self.create_timer(0.005, self._spin_once)  # 200 Hz

        # ── Publishers ────────────────────────────────────────────────
        self._imu_pub = self.create_publisher(Imu, "/imu/data", 10)

        # ── Subscribers ───────────────────────────────────────────────
        self._cmd_vel_sub = self.create_subscription(
            Twist, "/cmd_vel", self._on_cmd_vel, 10)

        # ── Watchdog ──────────────────────────────────────────────────
        self._last_cmd_time = self.get_clock().now()
        self._watchdog_timer = self.create_timer(WATCHDOG_S / 2, self._watchdog)
        self._motors_stopped = True

    # ── Serial poll ───────────────────────────────────────────────────

    def _spin_once(self) -> None:
        self._router.spin(timeout=0.0)

    # ── Incoming: IMU data from Arduino ──────────────────────────────

    def _on_dat(self, msg) -> None:
        if msg.sensor_id != SENSOR_IMU:
            return

        reading = parse_imu(msg)
        if reading is None:
            self.get_logger().warn("Malformed IMU payload — skipping")
            return

        imu_msg = Imu()
        imu_msg.header.stamp = self.get_clock().now().to_msg()
        imu_msg.header.frame_id = "imu_link"

        imu_msg.orientation.w = reading.qw
        imu_msg.orientation.x = reading.qx
        imu_msg.orientation.y = reading.qy
        imu_msg.orientation.z = reading.qz
        imu_msg.orientation_covariance = _diag3(_ORI_VAR)

        imu_msg.angular_velocity.x = reading.gx
        imu_msg.angular_velocity.y = reading.gy
        imu_msg.angular_velocity.z = reading.gz
        imu_msg.angular_velocity_covariance = _diag3(_GYRO_VAR)

        imu_msg.linear_acceleration.x = reading.ax
        imu_msg.linear_acceleration.y = reading.ay
        imu_msg.linear_acceleration.z = reading.az
        imu_msg.linear_acceleration_covariance = _diag3(_ACCEL_VAR)

        self._imu_pub.publish(imu_msg)

    # ── Incoming: cmd_vel from Nav2 ───────────────────────────────────

    def _on_cmd_vel(self, msg: Twist) -> None:
        self._last_cmd_time = self.get_clock().now()
        left_pwm, right_pwm = _twist_to_pwm(msg.linear.x, msg.angular.z)

        drive_msg = build_drive(self._tx_seq, left_pwm, right_pwm)
        self._tx_seq = (self._tx_seq + 1) % 1000
        self._mgr.send(drive_msg)
        self._motors_stopped = False

    # ── Watchdog: stop motors if cmd_vel goes silent ──────────────────

    def _watchdog(self) -> None:
        if self._motors_stopped:
            return
        elapsed = (self.get_clock().now() - self._last_cmd_time).nanoseconds / 1e9
        if elapsed > WATCHDOG_S:
            stop_msg = build_stop(self._tx_seq)
            self._tx_seq = (self._tx_seq + 1) % 1000
            self._mgr.send(stop_msg)
            self._motors_stopped = True
            self.get_logger().warn("cmd_vel watchdog: motors stopped")

    # ── Cleanup ───────────────────────────────────────────────────────

    def destroy_node(self) -> None:
        # Best-effort stop on shutdown
        try:
            stop_msg = build_stop(self._tx_seq)
            self._mgr.send(stop_msg)
        except Exception:
            pass
        self._mgr.close()
        super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = SerialBridgeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
