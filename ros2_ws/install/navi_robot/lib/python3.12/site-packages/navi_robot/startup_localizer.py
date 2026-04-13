"""
startup_localizer.py — Autonomous initial pose estimation for Navi.

On every startup:
  1. Loads the last saved pose from disk (if it exists) and publishes it to
     /initialpose so AMCL seeds particles near the last known location.
  2. Calls /reinitialize_global_localization to also spread particles across
     the whole map — guards against the robot being moved after shutdown.
  3. Spins the robot slowly in place while monitoring AMCL covariance.
  4. Stops spinning once AMCL has converged (position std dev < 0.3 m).
  5. Continuously saves the latest AMCL pose to disk so it is available
     on the next startup.

Publishes:
  /cmd_vel                  (geometry_msgs/Twist)   — spin-in-place during init
  /initialpose              (geometry_msgs/PoseWithCovarianceStamped)

Subscribes:
  /amcl_pose                (geometry_msgs/PoseWithCovarianceStamped)

Services called:
  /reinitialize_global_localization  (std_srvs/Empty)
"""

from __future__ import annotations

import math
import os
import yaml

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from geometry_msgs.msg import Twist, PoseWithCovarianceStamped
from std_srvs.srv import Empty

# ── Tuning ────────────────────────────────────────────────────────────────────

OSCILLATE_VEL_RAD_S = 0.3   # angular speed during oscillation (rad/s)
OSCILLATE_PERIOD_S  = 2.0   # seconds per half-swing (left then right)
CONVERGED_POS_M     = 0.3   # position std dev threshold to declare convergence
CONVERGED_YAW_R     = 0.25  # yaw std dev threshold
POSE_FILE           = os.path.expanduser("~/.ros/navi_last_pose.yaml")
SAVE_INTERVAL_S     = 2.0   # how often to save pose to disk


class StartupLocalizer(Node):

    def __init__(self) -> None:
        super().__init__("startup_localizer")

        # ── Publishers / subscribers ──────────────────────────────────
        latched = QoSProfile(depth=1,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)

        self._cmd_pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self._init_pub = self.create_publisher(
            PoseWithCovarianceStamped, "/initialpose", latched)

        self._amcl_sub = self.create_subscription(
            PoseWithCovarianceStamped,
            "/amcl_pose",
            self._on_amcl_pose,
            10)

        # ── State ─────────────────────────────────────────────────────
        self._converged = False
        self._latest_pose: PoseWithCovarianceStamped | None = None
        self._oscillate_direction = 1.0   # +1 = left, -1 = right
        self._oscillate_elapsed  = 0.0
        self._delayed_global_timer = None   # one-shot timer reference

        # ── Timers ────────────────────────────────────────────────────
        # Oscillate at 10 Hz until converged
        self._spin_timer = self.create_timer(0.1, self._publish_oscillate)
        # Save pose to disk periodically
        self._save_timer = self.create_timer(SAVE_INTERVAL_S, self._save_pose)

        # ── Boot sequence (runs once after a short delay so AMCL is up) ──
        self._boot_timer = self.create_timer(2.0, self._boot)

        self.get_logger().info("Startup localizer waiting for AMCL…")

    # ── Boot ──────────────────────────────────────────────────────────

    def _boot(self) -> None:
        """Runs once ~2 s after node start to give AMCL time to initialise."""
        self._boot_timer.cancel()

        # 1. Publish last saved pose as a coarse hint
        saved = self._load_pose()
        if saved:
            self.get_logger().info("Publishing saved pose hint to /initialpose")
            self._init_pub.publish(saved)
            # Give AMCL a moment to ingest the hint before scattering globally
            self._delayed_global_timer = self.create_timer(1.0, self._global_localize)
        else:
            self.get_logger().info("No saved pose found — going straight to global localisation")
            self._global_localize()

    def _global_localize(self) -> None:
        """Call AMCL's global localisation service (one-shot)."""
        if self._delayed_global_timer is not None:
            self._delayed_global_timer.cancel()
            self._delayed_global_timer = None
        client = self.create_client(Empty, "/reinitialize_global_localization")
        if not client.wait_for_service(timeout_sec=5.0):
            self.get_logger().warn(
                "/reinitialize_global_localization not available — "
                "relying on saved pose hint only")
            return
        client.call_async(Empty.Request())
        self.get_logger().info(
            "Global localisation triggered — spinning to converge…")

    # ── Oscillate (rock left/right) ───────────────────────────────────

    def _publish_oscillate(self) -> None:
        if self._converged:
            return
        # Flip direction every OSCILLATE_PERIOD_S seconds
        self._oscillate_elapsed += 0.1
        if self._oscillate_elapsed >= OSCILLATE_PERIOD_S:
            self._oscillate_elapsed = 0.0
            self._oscillate_direction *= -1.0
        twist = Twist()
        twist.angular.z = OSCILLATE_VEL_RAD_S * self._oscillate_direction
        self._cmd_pub.publish(twist)

    # ── AMCL pose callback ────────────────────────────────────────────

    def _on_amcl_pose(self, msg: PoseWithCovarianceStamped) -> None:
        self._latest_pose = msg

        if self._converged:
            return

        # Covariance is row-major 6×6: [x,y,z,roll,pitch,yaw]
        # Index 0  = var(x),  index 7  = var(y),  index 35 = var(yaw)
        cov = msg.pose.covariance
        pos_std  = math.sqrt(max(cov[0], cov[7]))
        yaw_std  = math.sqrt(abs(cov[35]))

        if pos_std < CONVERGED_POS_M and yaw_std < CONVERGED_YAW_R:
            self._converged = True
            self._spin_timer.cancel()

            # Stop the robot
            self._cmd_pub.publish(Twist())

            self.get_logger().info(
                f"Localised! pos_std={pos_std:.3f} m  yaw_std={math.degrees(yaw_std):.1f}°")

    # ── Pose persistence ──────────────────────────────────────────────

    def _save_pose(self) -> None:
        if self._latest_pose is None:
            return
        p = self._latest_pose.pose.pose
        data = {
            "position":    {"x": p.position.x,
                            "y": p.position.y,
                            "z": p.position.z},
            "orientation": {"x": p.orientation.x,
                            "y": p.orientation.y,
                            "z": p.orientation.z,
                            "w": p.orientation.w},
            "covariance":  list(self._latest_pose.pose.covariance),
        }
        os.makedirs(os.path.dirname(POSE_FILE), exist_ok=True)
        with open(POSE_FILE, "w") as f:
            yaml.dump(data, f)

    def _load_pose(self) -> PoseWithCovarianceStamped | None:
        if not os.path.exists(POSE_FILE):
            return None
        try:
            with open(POSE_FILE) as f:
                data = yaml.safe_load(f)
            msg = PoseWithCovarianceStamped()
            msg.header.frame_id = "map"
            msg.header.stamp = self.get_clock().now().to_msg()
            p = msg.pose.pose
            p.position.x    = data["position"]["x"]
            p.position.y    = data["position"]["y"]
            p.position.z    = data["position"]["z"]
            p.orientation.x = data["orientation"]["x"]
            p.orientation.y = data["orientation"]["y"]
            p.orientation.z = data["orientation"]["z"]
            p.orientation.w = data["orientation"]["w"]
            msg.pose.covariance = data["covariance"]
            return msg
        except Exception as e:
            self.get_logger().warn(f"Could not load saved pose: {e}")
            return None


def main(args=None) -> None:
    rclpy.init(args=args)
    node = StartupLocalizer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
