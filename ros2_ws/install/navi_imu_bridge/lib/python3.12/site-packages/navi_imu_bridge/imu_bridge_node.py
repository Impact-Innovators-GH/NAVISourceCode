"""
imu_bridge_node.py — ROS2 node that reads BNO055 data from the Arduino
via the navi_comm serial framework and publishes sensor_msgs/Imu.

Topic:  /imu/data  (sensor_msgs/Imu)
Frame:  imu_link

Usage (after colcon build):
    ros2 run navi_imu_bridge imu_bridge --ros-args -p port:=/dev/ttyACM0
"""

from __future__ import annotations

import sys
import os

# Make the navi_comm Python package importable without installing it.
_PYTHON_FILES = os.path.join(
    os.path.dirname(__file__), "../../../../production/pythonFiles"
)
sys.path.insert(0, os.path.abspath(_PYTHON_FILES))

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu
from builtin_interfaces.msg import Time

from navi_comm.serial_manager import SerialManager
from navi_comm.message_router import MessageRouter
from navi_comm.sensors.imu import parse_imu
from navi_comm.constants import MSG_DAT, SENSOR_IMU


# BNO055 typical noise figures — used to populate covariance matrices.
# Row-major 3×3, units: rad²/s² (gyro), m²/s⁴ (accel), rad² (orientation).
_GYRO_VAR  = 1.5e-5   # ~0.7 deg/s noise
_ACCEL_VAR = 8.0e-4   # ~0.028 m/s² noise
_ORI_VAR   = 1.0e-4   # fusion output, conservative


def _diag3(v: float) -> list[float]:
    """Return a flat 9-element diagonal covariance matrix."""
    return [v, 0.0, 0.0,
            0.0, v, 0.0,
            0.0, 0.0, v]


class ImuBridgeNode(Node):
    def __init__(self) -> None:
        super().__init__("imu_bridge")

        self.declare_parameter("port", "/dev/ttyACM0")
        port = self.get_parameter("port").get_parameter_value().string_value

        self._pub = self.create_publisher(Imu, "/imu/data", 10)

        self._mgr = SerialManager(port)
        self._mgr.open()
        self.get_logger().info(f"Opened serial port {port}")

        self._router = MessageRouter(self._mgr)
        self._router.register(MSG_DAT, self._on_dat)

        # Drive the router from a timer so ROS2 can still process signals.
        self._timer = self.create_timer(0.005, self._spin_once)  # 200 Hz poll

    def _spin_once(self) -> None:
        self._router.spin(timeout=0.0)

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

        self._pub.publish(imu_msg)

    def destroy_node(self) -> None:
        self._mgr.close()
        super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ImuBridgeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
