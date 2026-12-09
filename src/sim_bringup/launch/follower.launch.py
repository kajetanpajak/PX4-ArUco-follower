"""PX4 external flight mode following the configured ArUco marker.

Start after PX4 and sim.launch.py are up: the mode registers with PX4 on start.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    config_dir = os.path.join(get_package_share_directory('sim_bringup'), 'config')

    return LaunchDescription([
        Node(
            package='object_follower',
            executable='object_follower',
            parameters=[
                os.path.join(config_dir, 'aruco.yaml'),     # marker_id
                os.path.join(config_dir, 'follower.yaml'),
            ],
            output='screen',
        ),
    ])
