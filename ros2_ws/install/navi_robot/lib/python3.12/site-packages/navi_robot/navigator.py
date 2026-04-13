"""
navigator.py — Location-based navigation for Navi.

Loads named locations from locations.yaml and provides a simple
go_to(name) interface on top of Nav2's BasicNavigator.

This is the reusable core — swap terminal_commander.py for a web or
API layer later without touching this file.
"""

from __future__ import annotations

import math
import os
import yaml

from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult


LOCATIONS_FILE = os.path.join(
    os.path.dirname(__file__),
    '..', '..', '..', '..', 'share', 'navi_robot', 'config', 'locations.yaml')


def _yaw_to_quaternion(yaw: float) -> tuple[float, float, float, float]:
    """Convert yaw (radians) to quaternion (x, y, z, w)."""
    return 0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0)


def load_locations(path: str = LOCATIONS_FILE) -> dict:
    with open(path) as f:
        data = yaml.safe_load(f)
    return {k.lower(): v for k, v in data['locations'].items()}


class NaviNavigator:
    """Wraps BasicNavigator with named-location lookup."""

    def __init__(self) -> None:
        self._nav = BasicNavigator()
        self._locations = load_locations()

    def wait_until_ready(self) -> None:
        self._nav.waitUntilNav2Active()

    @property
    def location_names(self) -> list[str]:
        return sorted(self._locations.keys())

    def go_to(self, name: str) -> TaskResult:
        """
        Navigate to a named location.
        Returns TaskResult.SUCCEEDED, CANCELED, or FAILED.
        Blocks until navigation completes.
        """
        name = name.lower().strip()
        if name not in self._locations:
            raise KeyError(f"Unknown location: '{name}'. "
                           f"Known: {self.location_names}")

        loc = self._locations[name]
        qx, qy, qz, qw = _yaw_to_quaternion(loc['yaw'])

        goal = PoseStamped()
        goal.header.frame_id = 'map'
        goal.header.stamp = self._nav.get_clock().now().to_msg()
        goal.pose.position.x = float(loc['x'])
        goal.pose.position.y = float(loc['y'])
        goal.pose.orientation.x = qx
        goal.pose.orientation.y = qy
        goal.pose.orientation.z = qz
        goal.pose.orientation.w = qw

        self._nav.goToPose(goal)

        while not self._nav.isTaskComplete():
            feedback = self._nav.getFeedback()
            if feedback:
                dist = feedback.distance_remaining
                print(f"  {dist:.2f} m remaining…", end='\r', flush=True)

        print()  # newline after \r progress
        return self._nav.getResult()

    def cancel(self) -> None:
        self._nav.cancelTask()
