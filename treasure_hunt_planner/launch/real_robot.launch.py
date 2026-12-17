"""The treasure hunt on the real ROSbot: oracle, Nav2, PlanSys2, action executors (no simulation).

    export ROS_DOMAIN_ID=11
    ros2 launch treasure_hunt_planner real_robot.launch.py

The robot does not move until the mission controller is started, in a second terminal:

    ros2 run treasure_hunt_planner mission_controller --ros-args -p locations_file:=<same file>

or with controller:=true. Put the robot on "start" first: x, y, yaw are its pose in the map (AMCL).
The topics and frames of the robot for Nav2 are in config/nav2_params_rosbot.yaml.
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
    robot = LaunchConfiguration('robot')
    locations = {'locations_file': LaunchConfiguration('locations_file')}

    oracle = Node(package='treasure_hunt', executable='oracle', name='oracle', output='screen',
                  parameters=[LaunchConfiguration('clues_file')])

    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg, 'launch', 'navigation.launch.py')),
        launch_arguments={
            'map': LaunchConfiguration('map'),
            'params_file': os.path.join(pkg, 'config', 'nav2_params_rosbot.yaml'),
            'use_sim_time': 'false',
            'cmd_vel_topic': ['/', robot, '/cmd_vel'],
            'x': LaunchConfiguration('x'), 'y': LaunchConfiguration('y'),
            'yaw': LaunchConfiguration('yaw'),
        }.items())

    plansys2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('plansys2_bringup'), 'launch',
            'plansys2_bringup_launch_monolithic.py')),
        launch_arguments={
            'model_file': os.path.join(pkg, 'pddl', 'treasure_domain.pddl'),
            'params_file': os.path.join(pkg, 'config', 'plansys2_params.yaml'),
        }.items())

    executors = Node(
        package='treasure_hunt_planner', executable='action_executors', output='screen',
        parameters=[locations, {
            'image_topic': ['/', robot, '/camera/rgb/image_raw/compressed'],
            'camera_info_topic': ['/', robot, '/camera/rgb/camera_info'],
            'odom_topic': ['/', robot, '/odometry/filtered'],
            'cmd_vel_topic': ['/', robot, '/cmd_vel'],
            'search_speed': 0.5,
            'min_turn_speed': 0.5,      # the skid-steer wheels stall below this (Assignment 1)
            'center_tolerance': 60.0,   # px, image 320 px wide
        }])

    controller = Node(package='treasure_hunt_planner', executable='mission_controller',
                      output='screen', parameters=[locations],
                      condition=IfCondition(LaunchConfiguration('controller')))

    return LaunchDescription([
        DeclareLaunchArgument('robot', default_value='rosbot_1'),
        DeclareLaunchArgument('controller', default_value='false',
                              description='true: start the mission (the robot moves) right away'),
        DeclareLaunchArgument('map', default_value=os.path.join(pkg, 'maps', 'classroom.yaml')),
        DeclareLaunchArgument('locations_file', default_value=os.path.join(
            pkg, 'config', 'locations_classroom.yaml')),
        DeclareLaunchArgument('clues_file', default_value=os.path.join(
            get_package_share_directory('treasure_hunt'), 'config', 'clues.yaml')),
        DeclareLaunchArgument('x', default_value='-0.89'),
        DeclareLaunchArgument('y', default_value='0.04'),
        DeclareLaunchArgument('yaw', default_value='0.12'),
        oracle, navigation, plansys2, executors,
        TimerAction(period=10.0, actions=[controller]),
    ])
