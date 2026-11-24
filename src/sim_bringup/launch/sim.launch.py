"""ROS 2 side of the simulation: XRCE-DDS agent, camera bridge, ArUco tracker.

PX4 SITL + Gazebo run separately (see README), and so does the flight mode
(follower.launch.py), since it needs PX4 up to register.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def camera_bridge(context):
    world = LaunchConfiguration('world').perform(context)
    model = LaunchConfiguration('model').perform(context)
    # Default topic names of the mono_cam sensor (no <topic> set in its SDF).
    # Check with `gz topic -l` if the model or world changes.
    prefix = f'/world/{world}/model/{model}/link/camera_link/sensor/imager'
    image, info = f'{prefix}/image', f'{prefix}/camera_info'
    return [Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='camera_bridge',
        arguments=[
            f'{image}@sensor_msgs/msg/Image[gz.msgs.Image',
            f'{info}@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
        ],
        remappings=[(image, '/camera/image_raw'), (info, '/camera/camera_info')],
        output='screen',
    )]


def generate_launch_description():
    aruco_config = os.path.join(
        get_package_share_directory('sim_bringup'), 'config', 'aruco.yaml')

    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='aruco'),
        DeclareLaunchArgument('model', default_value='x500_mono_cam_down_0'),
        DeclareLaunchArgument('start_agent', default_value='true'),

        ExecuteProcess(
            cmd=['MicroXRCEAgent', 'udp4', '-p', '8888'],
            condition=IfCondition(LaunchConfiguration('start_agent')),
            output='screen',
        ),

        OpaqueFunction(function=camera_bridge),

        # Subscribes /camera/image_raw + /camera/camera_info,
        # publishes /aruco_detections and /aruco_tracker/debug.
        Node(
            package='aruco_opencv',
            executable='aruco_tracker_autostart',
            name='aruco_tracker',
            parameters=[aruco_config],
            output='screen',
        ),
    ])
