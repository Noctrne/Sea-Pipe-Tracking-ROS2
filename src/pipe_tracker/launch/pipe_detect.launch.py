"""Launch the bottom camera bridge + pipe detector.

Prerequisite: Gazebo world pipa_underwater.world is running
(./scripts/start_pipe_sim.sh from ~/ROV-Simulation, e.g. on Xvfb).

Run:
    ros2 launch pipe_tracker pipe_detect.launch.py
Optional:
    ros2 launch pipe_tracker pipe_detect.launch.py world:=pipa_underwater \
        model:=bluerov2_heavy_pipe snapshot_prefix:=/tmp/opencode/pipe_day1
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def launch_setup(context, *args, **kwargs):
    world = LaunchConfiguration('world').perform(context)
    model = LaunchConfiguration('model').perform(context)
    snapshot_prefix = LaunchConfiguration('snapshot_prefix').perform(context)

    gz_image_topic = (
        f'/world/{world}/model/{model}/link/base_link/sensor/bottom_camera/image'
    )

    params = [os.path.join(get_package_share_directory('pipe_tracker'), 'config', 'pipe.yaml')]
    if snapshot_prefix:
        params.append({'snapshot_prefix': snapshot_prefix})

    return [
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            name='bottom_camera_bridge',
            arguments=[f'{gz_image_topic}@sensor_msgs/msg/Image[gz.msgs.Image'],
            remappings=[(gz_image_topic, '/pipe_tracker/camera/image')],
            output='screen',
        ),
        Node(
            package='pipe_tracker',
            executable='pipe_detector',
            name='pipe_detector',
            output='screen',
            parameters=params,
        ),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='pipa_underwater'),
        DeclareLaunchArgument('model', default_value='bluerov2_heavy_pipe'),
        DeclareLaunchArgument('snapshot_prefix', default_value=''),
        OpaqueFunction(function=launch_setup),
    ])
