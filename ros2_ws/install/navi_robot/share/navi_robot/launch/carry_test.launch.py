"""
carry_test.launch.py — Minimal Nav2 stack for hand-carry localization testing.

Starts (no serial bridge, no EKF, no motor control):
  1. robot_state_publisher  — URDF → static TF frames
  2. rplidar                — LIDAR → /scan
  3. rf2o_laser_odometry    — scan matching → odom → base_link TF
  4. map_server + AMCL      — map + localization
  5. planner_server         — path planning only (no controller)
  6. lifecycle managers

Usage:
  ros2 launch navi_robot carry_test.launch.py
  ros2 launch navi_robot carry_test.launch.py map:=/home/navi/my_map.yaml
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, Command
from launch_ros.actions import Node


def generate_launch_description():

    pkg_navi = get_package_share_directory('navi_robot')

    map_arg = DeclareLaunchArgument(
        'map',
        default_value='/home/navi/my_map.yaml',
        description='Full path to map yaml file')

    # ── 1. Robot state publisher ──────────────────────────────────────
    urdf_file = os.path.join(pkg_navi, 'urdf', 'navi.urdf.xacro')
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': Command(['xacro ', urdf_file]),
            'use_sim_time': False,
        }])

    # ── 2. RPLIDAR ────────────────────────────────────────────────────
    from ament_index_python.packages import get_package_share_directory as gpsd
    pkg_rplidar = gpsd('rplidar_ros')
    from launch.actions import IncludeLaunchDescription
    from launch.launch_description_sources import PythonLaunchDescriptionSource
    rplidar = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_rplidar, 'launch', 'rplidar_a1_launch.py')),
        launch_arguments={'serial_port': '/dev/ttyUSB0',
                          'frame_id': 'laser'}.items())

    # ── 3. rf2o — owns odom→base_link TF directly (no EKF needed) ────
    rf2o = Node(
        package='rf2o_laser_odometry',
        executable='rf2o_laser_odometry_node',
        name='rf2o_laser_odometry',
        output='screen',
        parameters=[{
            'laser_scan_topic': '/scan',
            'odom_topic':       '/odom_rf2o',
            'publish_tf':       True,
            'base_frame_id':    'base_link',
            'odom_frame_id':    'odom',
            'freq':             20.0,
        }])

    # ── 4. Map server ─────────────────────────────────────────────────
    map_server = Node(
        package='nav2_map_server',
        executable='map_server',
        name='map_server',
        output='screen',
        parameters=[{
            'use_sim_time': False,
            'yaml_filename': LaunchConfiguration('map'),
        }])

    # ── 5. AMCL ───────────────────────────────────────────────────────
    params_file = os.path.join(pkg_navi, 'config', 'carry_test_params.yaml')
    amcl = Node(
        package='nav2_amcl',
        executable='amcl',
        name='amcl',
        output='screen',
        parameters=[params_file])

    # ── 6. Planner server ─────────────────────────────────────────────
    planner = Node(
        package='nav2_planner',
        executable='planner_server',
        name='planner_server',
        output='screen',
        parameters=[params_file])

    # ── 7. Lifecycle managers ─────────────────────────────────────────
    lm_loc = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_localization',
        output='screen',
        parameters=[params_file])

    lm_nav = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_navigation',
        output='screen',
        parameters=[params_file])

    return LaunchDescription([
        map_arg,
        robot_state_publisher,
        rplidar,
        rf2o,
        map_server,
        amcl,
        planner,
        lm_loc,
        lm_nav,
    ])
