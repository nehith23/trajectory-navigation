from setuptools import setup
import os
from glob import glob
from pathlib import Path as FilePath

package_name = 'trajectory_nav'

setup(
    name=package_name,
    version='1.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'),
            glob(os.path.join('launch', '*launch.[pxy][yma]*'))),
        (os.path.join('share', package_name, 'config'),
            glob(os.path.join('config', '*.yaml'))),
        (os.path.join('share', package_name, 'rviz'),
            glob(os.path.join('rviz', '*.rviz'))),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Student',
    maintainer_email='student@university.edu',
    description='Path smoothing, trajectory generation, and trajectory tracking for a differential drive robot',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'waypoint_publisher = trajectory_nav.waypoint_publisher_node:main',
            'path_smoother = trajectory_nav.path_smoother_node:main',
            'trajectory_generator = trajectory_nav.trajectory_generator_node:main',
            'trajectory_controller = trajectory_nav.trajectory_controller_node:main',
            'robot_path_tracker = trajectory_nav.robot_path_tracker_node:main',
        ],
    },
)
