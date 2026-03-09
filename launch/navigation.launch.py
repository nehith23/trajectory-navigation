"""
Launch file: Navigation nodes only (no Gazebo).

Useful for testing with a different simulator, RViz-only, or real hardware.

Usage:
    ros2 launch trajectory_nav navigation.launch.py
"""

import os
from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    pkg_dir = get_package_share_directory('trajectory_nav')
    params_file = os.path.join(pkg_dir, 'config', 'params.yaml')

    return LaunchDescription([
        Node(
            package='trajectory_nav',
            executable='waypoint_publisher',
            name='waypoint_publisher',
            parameters=[params_file],
            output='screen',
        ),
        Node(
            package='trajectory_nav',
            executable='path_smoother',
            name='path_smoother',
            parameters=[params_file],
            output='screen',
        ),
        Node(
            package='trajectory_nav',
            executable='trajectory_generator',
            name='trajectory_generator',
            parameters=[params_file],
            output='screen',
        ),
        Node(
            package='trajectory_nav',
            executable='trajectory_controller',
            name='trajectory_controller',
            parameters=[params_file],
            output='screen',
        ),
    ])
