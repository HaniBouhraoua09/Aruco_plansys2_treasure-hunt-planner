"""Simulation for Assignment 2: treasure_world + erl1 robot + bridges + EKF + RViz.

Same nodes as erl1/launch/spawn_assignment2.launch.py, but safe for workspace
paths that contain spaces:
  * the robot description is generated with the xacro Python API (no shell),
  * the world path passed to `gz sim` (run through a shell) is quoted.
It also adds the erl1 models folder (ArUco boxes) to GZ_SIM_RESOURCE_PATH and
bridges /scan, which Nav2 / SLAM will need.
"""
import os

import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _models_dir(pkg_erl1):
    """erl1 does not install models/: look for them in the source tree."""
    installed = os.path.join(pkg_erl1, 'models')
    if os.path.isdir(installed):
        return installed
    # <ws>/install/erl1/share/erl1 -> <ws>/src/erl1/models
    ws = os.path.abspath(os.path.join(pkg_erl1, '..', '..', '..', '..'))
    return os.path.join(ws, 'src', 'erl1', 'models')


def _launch_setup(context):
    pkg_erl1 = get_package_share_directory('erl1')
    pkg_ros_gz_sim = get_package_share_directory('ros_gz_sim')

    # Gazebo resource path: package://erl1/... and model://aruco_box_N
    paths = [os.path.dirname(pkg_erl1), _models_dir(pkg_erl1)]
    old = os.environ.get('GZ_SIM_RESOURCE_PATH', '')
    os.environ['GZ_SIM_RESOURCE_PATH'] = os.pathsep.join(paths + ([old] if old else []))

    world = os.path.join(pkg_erl1, 'worlds', LaunchConfiguration('world').perform(context))
    urdf = os.path.join(pkg_erl1, 'urdf', 'my_robot.urdf')
    robot_description = xacro.process_file(urdf).toxml()

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg_ros_gz_sim, 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': f"'{world}' -r -v1", 'on_exit_shutdown': 'true'}.items(),
    )

    spawn = Node(
        package='ros_gz_sim', executable='create', output='screen',
        arguments=['-name', 'my_robot', '-topic', 'robot_description',
                   '-x', LaunchConfiguration('x'), '-y', LaunchConfiguration('y'),
                   '-z', '0.5', '-Y', LaunchConfiguration('yaw')],
        parameters=[{'use_sim_time': True}],
    )

    robot_state_publisher = Node(
        package='robot_state_publisher', executable='robot_state_publisher', output='screen',
        parameters=[{'robot_description': robot_description, 'use_sim_time': True}],
    )

    bridge = Node(
        package='ros_gz_bridge', executable='parameter_bridge', output='screen',
        arguments=[
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
            '/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
            '/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
            '/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model',
            '/camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
            '/camera_joint/cmd_pos@std_msgs/msg/Float64]gz.msgs.Double',
            '/imu@sensor_msgs/msg/Imu[gz.msgs.IMU',
            '/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
        ],
        parameters=[{'use_sim_time': True}],
    )

    image_bridge = Node(
        package='ros_gz_image', executable='image_bridge', output='screen',
        arguments=['/camera/image'],
        parameters=[{'use_sim_time': True, 'camera.image.compressed.jpeg_quality': 75}],
    )

    ekf = Node(
        package='robot_localization', executable='ekf_node', name='ekf_filter_node',
        output='screen',
        parameters=[os.path.join(pkg_erl1, 'config', 'ekf.yaml'), {'use_sim_time': True}],
    )

    rviz = Node(
        package='rviz2', executable='rviz2',
        arguments=['-d', os.path.join(pkg_erl1, 'rviz', 'urdf.rviz')],
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(LaunchConfiguration('rviz')),
    )

    return [gazebo, spawn, robot_state_publisher, bridge, image_bridge, ekf, rviz]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='true', description='Open RViz'),
        DeclareLaunchArgument('world', default_value='treasure_world.sdf'),
        DeclareLaunchArgument('x', default_value='0.0'),
        DeclareLaunchArgument('y', default_value='-2.0'),   # wall in the origin
        DeclareLaunchArgument('yaw', default_value='0.0'),
        OpaqueFunction(function=_launch_setup),
    ])
