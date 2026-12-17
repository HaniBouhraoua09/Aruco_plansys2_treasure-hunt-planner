import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    clues = os.path.join(get_package_share_directory('treasure_hunt'), 'config', 'clues.yaml')
    return LaunchDescription([
        Node(package='treasure_hunt', executable='oracle', name='oracle',
             parameters=[clues], output='screen'),
    ])
