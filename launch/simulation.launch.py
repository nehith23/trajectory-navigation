"""
Launch file: Full simulation pipeline.

Launches TurtleBot3 Burger in Gazebo (empty world) + all four trajectory_nav
nodes with parameters from config/params.yaml.

Usage:
    export TURTLEBOT3_MODEL=burger
    ros2 launch trajectory_nav simulation.launch.py
"""

import os
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    # Paths
    pkg_dir = get_package_share_directory('trajectory_nav')
    params_file = os.path.join(pkg_dir, 'config', 'params.yaml')

    # TurtleBot3 Gazebo launch
    tb3_gazebo_dir = get_package_share_directory('turtlebot3_gazebo')
    tb3_world_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(tb3_gazebo_dir, 'launch', 'empty_world.launch.py')
        ),
    )

    # Our navigation nodes
    waypoint_pub = Node(
        package='trajectory_nav',
        executable='waypoint_publisher',
        name='waypoint_publisher',
        parameters=[params_file],
        output='screen',
    )

    path_smoother = Node(
        package='trajectory_nav',
        executable='path_smoother',
        name='path_smoother',
        parameters=[params_file],
        output='screen',
    )

    traj_gen = Node(
        package='trajectory_nav',
        executable='trajectory_generator',
        name='trajectory_generator',
        parameters=[params_file],
        output='screen',
    )

    traj_ctrl = Node(
        package='trajectory_nav',
        executable='trajectory_controller',
        name='trajectory_controller',
        parameters=[params_file],
        output='screen',
    )

    return LaunchDescription([
        tb3_world_launch,
        waypoint_pub,
        path_smoother,
        traj_gen,
        traj_ctrl,
    ])
