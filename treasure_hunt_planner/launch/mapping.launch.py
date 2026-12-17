"""Mapping with the real ROSbot: slam_toolbox (online async) with config/slam_rosbot.yaml.

    export ROS_DOMAIN_ID=11
    ros2 launch treasure_hunt_planner mapping.launch.py

The lidar topic and the frame names (rosbot_1/...) of the robot are in config/slam_rosbot.yaml.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    pkg = get_package_share_directory('treasure_hunt_planner')
    return LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory('slam_toolbox'), 'launch',
                'online_async_launch.py')),
            launch_arguments={
                'use_sim_time': 'false',
                'slam_params_file': os.path.join(pkg, 'config', 'slam_rosbot.yaml'),
            }.items()),
    ])
