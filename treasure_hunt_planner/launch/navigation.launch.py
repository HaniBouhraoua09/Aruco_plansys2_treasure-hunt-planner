"""Nav2 for the treasure world: map_server + AMCL + planner/controller/behaviors/bt_navigator.

The map (maps/treasure_world.yaml) is drawn from the walls of treasure_world.sdf by
scripts/sdf_to_map.py. AMCL starts from the spawn pose of the robot (x, y, yaw arguments).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterValue


def generate_launch_description():
    pkg = get_package_share_directory('treasure_hunt_planner')
    params = LaunchConfiguration('params_file')
    use_sim_time = {'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'),
                                                   value_type=bool)}
    remap = [('/tf', 'tf'), ('/tf_static', 'tf_static'),
             ('cmd_vel', LaunchConfiguration('cmd_vel_topic'))]

    def nav_node(package, executable, name=None, extra=None):
        return Node(package=package, executable=executable, name=name or executable,
                    output='screen', parameters=[params, use_sim_time] + (extra or []),
                    remappings=remap, arguments=['--ros-args', '--log-level',
                                                 LaunchConfiguration('log_level')])

    initial_pose = {
        'initial_pose.x': ParameterValue(LaunchConfiguration('x'), value_type=float),
        'initial_pose.y': ParameterValue(LaunchConfiguration('y'), value_type=float),
        'initial_pose.yaw': ParameterValue(LaunchConfiguration('yaw'), value_type=float),
    }

    nodes = [
        nav_node('nav2_map_server', 'map_server',
                 extra=[{'yaml_filename': LaunchConfiguration('map')}]),
        nav_node('nav2_amcl', 'amcl', extra=[initial_pose]),
        nav_node('nav2_planner', 'planner_server'),
        nav_node('nav2_controller', 'controller_server'),
        nav_node('nav2_behaviors', 'behavior_server'),
        nav_node('nav2_bt_navigator', 'bt_navigator'),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_navigation', output='screen',
             parameters=[use_sim_time, {
                 'autostart': True,
                 'node_names': ['map_server', 'amcl', 'planner_server', 'controller_server',
                                'behavior_server', 'bt_navigator']}]),
    ]

    return LaunchDescription([
        DeclareLaunchArgument('map', default_value=os.path.join(pkg, 'maps',
                                                                'treasure_world.yaml')),
        DeclareLaunchArgument('params_file', default_value=os.path.join(pkg, 'config',
                                                                        'nav2_params.yaml')),
        DeclareLaunchArgument('x', default_value='0.0'),
        DeclareLaunchArgument('y', default_value='-2.0'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('cmd_vel_topic', default_value='/cmd_vel'),
        DeclareLaunchArgument('log_level', default_value='warn'),
    ] + nodes)
