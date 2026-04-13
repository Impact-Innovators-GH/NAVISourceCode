"""
bridge_node.py
──────────────────────────────────────────────────────────────────────────────
ROS2 node: Nav2 /cmd_vel  →  Arduino serial DRIVE / STOP commands.

Subscribes to /cmd_vel (geometry_msgs/Twist) published by Nav2 and converts
each velocity command into a differential-drive PWM pair sent to the Arduino
Uno R4 Minima over USB serial using the existing navi_comm library.

Differential drive math
───────────────────────
  left_vel  = linear_x − angular_z × (wheel_base / 2)
  right_vel = linear_x + angular_z × (wheel_base / 2)

  Each velocity is clamped to ±max_linear_speed then scaled to ±max_pwm.
  Positive PWM → forward.  Negative PWM → backward.
  Pure rotation (linear_x=0, angular_z≠0) → equal-and-opposite PWM values.

ROS2 parameters
───────────────
  serial_port      (str,   default /dev/ttyACM0)
  baud_rate        (int,   default 115200)
  wheel_base       (float, default 0.30 m)   — tune to your robot
  max_linear_speed (float, default 0.50 m/s) — Nav2 max speed
  max_pwm          (int,   default 255)
  cmd_vel_timeout  (float, default 0.50 s)   — watchdog period
  deadband         (float, default 0.01)     — fraction of max_pwm below which
                                               both motors are stopped

Usage
─────
  ros2 run nav_serial_bridge bridge_node
  ros2 run nav_serial_bridge bridge_node --ros-args -p wheel_base:=0.25
"""

import sys
import threading

# Import the navi_comm library from the production tree without installing it.
sys.path.insert(0, '/home/navi/navi_ws/production/pythonFiles')

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist

from navi_comm.serial_manager import SerialManager
from navi_comm.message_builder import build_drive, build_stop
from navi_comm.protocol import next_seq
from navi_comm.constants import BAUD_RATE


class NavSerialBridge(Node):

    def __init__(self):
        super().__init__('nav_serial_bridge')

        # ── Declare parameters ────────────────────────────────────────────────
        self.declare_parameter('serial_port',      '/dev/ttyACM0')
        self.declare_parameter('baud_rate',        BAUD_RATE)
        self.declare_parameter('wheel_base',       0.30)
        self.declare_parameter('max_linear_speed', 0.50)
        self.declare_parameter('max_pwm',          255)
        self.declare_parameter('cmd_vel_timeout',  0.50)
        self.declare_parameter('deadband',         0.01)

        port = self.get_parameter('serial_port').value
        baud = self.get_parameter('baud_rate').value

        # ── Serial connection ─────────────────────────────────────────────────
        self._serial = SerialManager(port, baud)
        self._serial.open()
        self.get_logger().info(f'Serial open: {port} @ {baud}')

        # ── Internal state (protected by _lock) ───────────────────────────────
        self._lock      = threading.Lock()
        self._seq       = 0
        self._is_moving = False
        self._watchdog  = None

        # ── Subscriber ───────────────────────────────────────────────────────
        self.create_subscription(Twist, '/cmd_vel', self._on_cmd_vel, 10)

        self.get_logger().info('nav_serial_bridge ready — listening on /cmd_vel')

    # ── Subscriber callback ───────────────────────────────────────────────────

    def _on_cmd_vel(self, msg: Twist):
        self._reset_watchdog()

        wheel_base = self.get_parameter('wheel_base').value
        max_speed  = self.get_parameter('max_linear_speed').value
        max_pwm    = self.get_parameter('max_pwm').value
        deadband   = self.get_parameter('deadband').value

        lx = msg.linear.x
        az = msg.angular.z

        # Differential drive decomposition
        left_vel  = lx - az * wheel_base / 2.0
        right_vel = lx + az * wheel_base / 2.0

        # Clamp to [-1, 1] then scale to PWM range
        left_pwm  = int(max(-1.0, min(1.0, left_vel  / max_speed)) * max_pwm)
        right_pwm = int(max(-1.0, min(1.0, right_vel / max_speed)) * max_pwm)

        # Apply deadband: if both outputs are tiny, treat as stopped
        threshold = int(deadband * max_pwm)
        if abs(left_pwm) <= threshold and abs(right_pwm) <= threshold:
            self._send_stop('cmd_vel zero')
        else:
            self._send_drive(left_pwm, right_pwm)

    # ── Motor command helpers ─────────────────────────────────────────────────

    def _send_drive(self, left_pwm: int, right_pwm: int):
        with self._lock:
            msg = build_drive(self._seq, left_pwm, right_pwm)
            self._seq = next_seq(self._seq)
            self._is_moving = True
        self._serial.send(msg)
        self.get_logger().debug(f'DRIVE  L={left_pwm:+4d}  R={right_pwm:+4d}')

    def _send_stop(self, reason: str = ''):
        with self._lock:
            if not self._is_moving:
                return
            msg = build_stop(self._seq)
            self._seq = next_seq(self._seq)
            self._is_moving = False
        self._serial.send(msg)
        self.get_logger().info(f'STOP ({reason})')

    # ── Watchdog ──────────────────────────────────────────────────────────────

    def _reset_watchdog(self):
        timeout = self.get_parameter('cmd_vel_timeout').value
        with self._lock:
            if self._watchdog is not None:
                self._watchdog.cancel()
            self._watchdog = threading.Timer(timeout, self._watchdog_fired)
            self._watchdog.daemon = True
            self._watchdog.start()

    def _watchdog_fired(self):
        self.get_logger().warn('cmd_vel timeout — no command received, stopping motors')
        with self._lock:
            msg = build_stop(self._seq)
            self._seq = next_seq(self._seq)
            self._is_moving = False
        self._serial.send(msg)

    # ── Lifecycle ─────────────────────────────────────────────────────────────

    def destroy_node(self):
        with self._lock:
            if self._watchdog is not None:
                self._watchdog.cancel()
        # Best-effort stop on shutdown
        try:
            with self._lock:
                stop_msg = build_stop(self._seq)
                self._seq = next_seq(self._seq)
            self._serial.send(stop_msg)
        except Exception:
            pass
        self._serial.close()
        super().destroy_node()


# ── Entry point ───────────────────────────────────────────────────────────────

def main(args=None):
    rclpy.init(args=args)
    node = NavSerialBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
