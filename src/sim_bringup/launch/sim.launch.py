"""ROS 2 side of the simulation: XRCE-DDS agent, camera bridge, ArUco tracker.

PX4 SITL + Gazebo run separately (see README), and so does the flight mode
(follower.launch.py), since it needs PX4 up to register.

The Gazebo world is detected from the running simulation, so start PX4 first.
"""

import os
import re
import subprocess
import time

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def detect_world(context):
    """Set the 'world' launch configuration from the running Gazebo.

    Same check PX4 uses to find a running world: its /world/<name>/clock topic.
    """
    deadline = time.monotonic() + 60.0
    while True:
        try:
            topics = subprocess.run(['gz', 'topic', '-l'], capture_output=True, text=True,
                                    timeout=10).stdout
        except subprocess.TimeoutExpired:
            topics = ''
        match = re.search(r'^/world/([^/]+)/clock$', topics, re.MULTILINE)
        if match:
            context.launch_configurations['world'] = match.group(1)
            print(f'[sim.launch.py] Gazebo world: {match.group(1)}')
            return []
        if time.monotonic() > deadline:
            raise RuntimeError('No running Gazebo world found: start PX4 first')
        print('[sim.launch.py] Waiting for Gazebo (start PX4 first)...')
        time.sleep(2.0)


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

def target_position_bridge(context):
    world = LaunchConfiguration('world').perform(context)
    
    pose_srv = f'/world/{world}/set_pose'
    clock = f'/world/{world}/clock'
    return [Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='target_position_bridge',
        arguments=[
            f'{pose_srv}@ros_gz_interfaces/srv/SetEntityPose',
            f'{clock}@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
        ],
        remappings=[(clock, '/clock'),],
        output='screen',
    )]


def generate_launch_description():
    aruco_config = os.path.join(
        get_package_share_directory('sim_bringup'), 'config', 'aruco.yaml')
    
    target_sdf = os.path.join(
    get_package_share_directory('sim_bringup'),
    'models', 'moving_target', 'model.sdf')

    return LaunchDescription([
        OpaqueFunction(function=detect_world),

        DeclareLaunchArgument('model', default_value='x500_mono_cam_down_0'),
        DeclareLaunchArgument('start_agent', default_value='true'),
        DeclareLaunchArgument('target_model', default_value='moving_target'),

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
        
        ExecuteProcess(
            cmd=[
                'gz', 'service',
                '-s', ['/world/', LaunchConfiguration('world'), '/create'],
                '--reqtype', 'gz.msgs.EntityFactory',
                '--reptype', 'gz.msgs.Boolean',
                '--timeout', '5000',
                '--req',
                [
                    f'sdf_filename: "{target_sdf}", name: "',
                    LaunchConfiguration('target_model'),
                    '", allow_renaming: false',
                ],
            ],
            output='screen',
        ),

        OpaqueFunction(function=target_position_bridge),

        Node(
            package='sim_bringup',
            executable='move_target.py',
            name='move_target',
            parameters=[{
                'use_sim_time': True,
                'world': LaunchConfiguration('world'),
                'entity': LaunchConfiguration('target_model'),
                'length': 4.0,
                'width': 3.0,
                'speed': 0.2,
                'start_x': 0.0,
                'start_y': 0.0,
                'z': 0.0,
                'start_delay': 5.0,
            }],
            output='screen',
        ),

    ])
