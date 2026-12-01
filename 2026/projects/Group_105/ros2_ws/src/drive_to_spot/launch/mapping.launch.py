"""
Build a map with Cartographer, live or from a recording.

The map's origin is where the robot stands when this starts, or where the
recording starts. Start at the spot beside the path, parallel to it.
"""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    config = Path(get_package_share_directory('drive_to_spot')) / 'config'
    sim_time = {'use_sim_time': ParameterValue(
        LaunchConfiguration('use_sim_time'), value_type=bool)}
    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time', default_value='false',
            description='take the time from /clock: the simulation, or a replay with --clock'),
        DeclareLaunchArgument('rviz', default_value='true', description='show the map in RViz'),
        Node(
            package='cartographer_ros',
            executable='cartographer_node',
            name='cartographer_node',
            parameters=[sim_time],
            arguments=['-configuration_directory', str(config),
                       '-configuration_basename', 'mapping.lua'],
            output='screen',
        ),
        Node(
            package='cartographer_ros',
            executable='cartographer_occupancy_grid_node',
            name='cartographer_occupancy_grid_node',
            parameters=[sim_time],
            arguments=['-resolution', '0.05', '-publish_period_sec', '1.0'],
            output='screen',
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            arguments=['-d', PathJoinSubstitution(
                [FindPackageShare('turtlebot3_cartographer'), 'rviz', 'tb3_cartographer.rviz'])],
            parameters=[sim_time],
            condition=IfCondition(LaunchConfiguration('rviz')),
        ),
    ])
