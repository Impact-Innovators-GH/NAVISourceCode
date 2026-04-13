"""
terminal_commander.py — Terminal interface for sending Navi to named locations.

Usage (after colcon build and sourcing):
  ros2 run navi_robot terminal_commander

Commands:
  <location name>   Send robot to that location
  list              Print all known locations
  cancel            Cancel current navigation
  quit / exit       Shut down
"""

from __future__ import annotations

import rclpy
from nav2_simple_commander.robot_navigator import TaskResult

from navi_robot.navigator import NaviNavigator


def main(args=None) -> None:
    rclpy.init(args=args)

    print("Navi terminal commander starting…")
    nav = NaviNavigator()

    print("Waiting for Nav2 to be ready…")
    nav.wait_until_ready()

    print(f"\nNav2 ready. Known locations: {', '.join(nav.location_names)}")
    print("Type a location name to navigate, 'list' to show locations, "
          "'cancel' to stop, 'quit' to exit.\n")

    try:
        while True:
            try:
                cmd = input("navi> ").strip().lower()
            except EOFError:
                break

            if not cmd:
                continue

            if cmd in ('quit', 'exit'):
                break

            if cmd == 'list':
                print("Known locations:")
                for name in nav.location_names:
                    print(f"  {name}")
                continue

            if cmd == 'cancel':
                nav.cancel()
                print("Navigation cancelled.")
                continue

            try:
                print(f"Navigating to '{cmd}'…")
                result = nav.go_to(cmd)
                if result == TaskResult.SUCCEEDED:
                    print(f"Arrived at '{cmd}'.")
                elif result == TaskResult.CANCELED:
                    print("Navigation was cancelled.")
                else:
                    print(f"Navigation failed (result: {result}).")
            except KeyError as e:
                print(e)

    except KeyboardInterrupt:
        pass
    finally:
        nav.cancel()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
