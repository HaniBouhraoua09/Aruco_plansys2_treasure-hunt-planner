"""Everything for Assignment 2: simulation, oracle, Nav2, PlanSys2, action executors, controller.

    ros2 launch treasure_hunt_planner treasure_hunt.launch.py
    ros2 launch treasure_hunt_planner treasure_hunt.launch.py clues_file:=/path/to/other_clues.yaml

Arguments: rviz, clues_file, locations_file, x / y / yaw (spawn pose = "start"),
           controller (false: start the mission controller by hand).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('treasure_hunt_planner')
    pkg_th = get_package_share_directory('treasure_hunt')
    launch_dir = os.path.join(pkg, 'launch')
    pose = {'x': LaunchConfiguration('x'), 'y': LaunchConfiguration('y'),
            'yaw': LaunchConfiguration('yaw')}

    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(launch_dir, 'sim.launch.py')),
        launch_arguments={**pose, 'rviz': LaunchConfiguration('rviz')}.items())

    oracle = Node(package='treasure_hunt', executable='oracle', name='oracle', output='screen',
                  parameters=[LaunchConfiguration('clues_file')])

    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(launch_dir, 'navigation.launch.py')),
        launch_arguments=pose.items())

    plansys2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('plansys2_bringup'), 'launch',
            'plansys2_bringup_launch_monolithic.py')),
        launch_arguments={
            'model_file': os.path.join(pkg, 'pddl', 'treasure_domain.pddl'),
            'params_file': os.path.join(pkg, 'config', 'plansys2_params.yaml'),
        }.items())

    executors = Node(package='treasure_hunt_planner', executable='action_executors',
                     output='screen',
                     parameters=[{'locations_file': LaunchConfiguration('locations_file')}])

    controller = Node(package='treasure_hunt_planner', executable='mission_controller',
                      output='screen', condition=IfCondition(LaunchConfiguration('controller')),
                      parameters=[{'locations_file': LaunchConfiguration('locations_file')}])

    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('controller', default_value='true'),
        DeclareLaunchArgument('clues_file',
                              default_value=os.path.join(pkg_th, 'config', 'clues.yaml')),
        DeclareLaunchArgument('locations_file',
                              default_value=os.path.join(pkg_th, 'config', 'locations.yaml')),
        DeclareLaunchArgument('x', default_value='0.0'),
        DeclareLaunchArgument('y', default_value='-2.0'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
        sim,
        oracle,
        TimerAction(period=5.0, actions=[navigation]),   # after Gazebo publishes /clock, /scan
        plansys2,
        executors,
        TimerAction(period=15.0, actions=[controller]),  # after Nav2 and AMCL are up
    ])
