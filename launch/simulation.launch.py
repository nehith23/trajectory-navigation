"""
Launch file: Full simulation pipeline with RViz visualization.

Launches TurtleBot3 Burger in Gazebo (empty world) + all trajectory_nav
nodes + RViz with navigation config for live path tracking.

Usage:
    export TURTLEBOT3_MODEL=burger
    ros2 launch trajectory_nav simulation.launch.py
"""

import os
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    # Paths
    pkg_dir = get_package_share_directory('trajectory_nav')
    params_file = os.path.join(pkg_dir, 'config', 'params.yaml')
    rviz_config = os.path.join(pkg_dir, 'rviz', 'navigation.rviz')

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

    path_tracker = Node(
        package='trajectory_nav',
        executable='robot_path_tracker',
        name='robot_path_tracker',
        output='screen',
    )

    # RViz with navigation config
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config],
        output='screen',
    )

    return LaunchDescription([
        tb3_world_launch,
        waypoint_pub,
        path_smoother,
        traj_gen,
        traj_ctrl,
        path_tracker,
        rviz,
    ])
