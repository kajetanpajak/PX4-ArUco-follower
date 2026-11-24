"""PX4 external flight mode following the configured ArUco marker.

Start after PX4 and sim.launch.py are up: the mode registers with PX4 on start.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    aruco_config = os.path.join(
        get_package_share_directory('sim_bringup'), 'config', 'aruco.yaml')

    return LaunchDescription([
        Node(
            package='object_follower',
            executable='object_follower',
            parameters=[aruco_config],
            output='screen',
        ),
    ])
