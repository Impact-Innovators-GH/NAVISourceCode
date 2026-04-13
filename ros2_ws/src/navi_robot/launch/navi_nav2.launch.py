"""
navi_nav2.launch.py — Full Nav2 stack for Navi robot.

Starts:
  1. robot_state_publisher  (URDF → TF static frames)
  2. rplidar                (LIDAR → /scan)
  3. rf2o_laser_odometry    (scan matching → /odom_rf2o)
  4. navi_imu_bridge        (Arduino BNO055 → /imu/data)
  5. robot_localization EKF (rf2o + IMU → /odometry/filtered, odom→base_link TF)
  6. nav2_bringup           (map_server, AMCL, planner, controller, bt_navigator…)

Usage:
  ros2 launch navi_robot navi_nav2.launch.py map:=/home/navi/my_map.yaml
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, Command
from launch_ros.actions import Node


def generate_launch_description():

    pkg_navi    = get_package_share_directory('navi_robot')
    pkg_nav2    = get_package_share_directory('nav2_bringup')
    pkg_rplidar = get_package_share_directory('rplidar_ros')

    # ── Launch arguments ──────────────────────────────────────────────
    map_arg = DeclareLaunchArgument(
        'map',
        default_value='/home/navi/my_map.yaml',
        description='Full path to map yaml file')

    port_arg = DeclareLaunchArgument(
        'port',
        default_value='/dev/ttyACM0',
        description='Arduino serial port')

    # ── 1. Robot state publisher (URDF → TF) ─────────────────────────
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
    rplidar = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_rplidar, 'launch', 'rplidar_a1_launch.py')),
        launch_arguments={'serial_port': '/dev/ttyUSB0',
                          'frame_id': 'laser'}.items())

    # ── 3. rf2o laser odometry ────────────────────────────────────────
    # publish_tf=False — robot_localization owns the odom→base_link TF
    rf2o = Node(
        package='rf2o_laser_odometry',
        executable='rf2o_laser_odometry_node',
        name='rf2o_laser_odometry',
        output='screen',
        parameters=[{
            'laser_scan_topic': '/scan',
            'odom_topic':       '/odom_rf2o',
            'publish_tf':       False,
            'base_frame_id':    'base_link',
            'odom_frame_id':    'odom',
            'freq':             20.0,
        }])

    # ── 4. Serial bridge (BNO055 IMU + cmd_vel → Arduino) ────────────
    imu_bridge = Node(
        package='navi_imu_bridge',
        executable='serial_bridge',
        name='serial_bridge',
        output='screen',
        parameters=[{'port': LaunchConfiguration('port')}])

    # ── 5. robot_localization EKF ─────────────────────────────────────
    ekf = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        output='screen',
        parameters=[os.path.join(pkg_navi, 'config', 'ekf.yaml')])

    # ── 6. Startup localizer (global loc + spin to converge) ─────────
    startup_localizer = Node(
        package='navi_robot',
        executable='startup_localizer',
        name='startup_localizer',
        output='screen')

    # ── 7. Nav2 bringup ───────────────────────────────────────────────
    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_nav2, 'launch', 'bringup_launch.py')),
        launch_arguments={
            'map':          LaunchConfiguration('map'),
            'use_sim_time': 'false',
            'params_file':  os.path.join(pkg_navi, 'config', 'nav2_params.yaml'),
        }.items())

    return LaunchDescription([
        map_arg,
        port_arg,
        robot_state_publisher,
        rplidar,
        rf2o,
        imu_bridge,
        ekf,
        nav2,
        startup_localizer,
    ])
