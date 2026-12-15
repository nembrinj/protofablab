"""
The tracker in driving mode and the follower: on the robot, or with everything on one computer.

On the robot, the scans, the odometry and the speed commands stay on the
robot, so the following does not wait for the Wi-Fi.
"""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def share(package):
    return Path(get_package_share_directory(package))


def generate_launch_description():
    follower_params = str(share('walker_follower') / 'config' / 'params.yaml')
    return LaunchDescription([
        DeclareLaunchArgument(
            'facing_angle_rad',
            description='direction of the walking path in the scan: 1.5708 with the path '
                        "on the robot's left, -1.5708 on its right"),
        DeclareLaunchArgument(
            'hold_heading', default_value='true',
            description="turn the robot back to the path's direction while it follows"),
        DeclareLaunchArgument(
            'zone_half_length_m', default_value='2.5',
            description='half of the path length the tracker watches while the robot is parked'),
        DeclareLaunchArgument(
            'use_sim_time', default_value='false',
            description='take the time from /clock, for a replay with ros2 bag play --clock'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                str(share('lidar_person_tracker') / 'launch' / 'tracker.launch.py')),
            launch_arguments={
                'facing_angle_rad': LaunchConfiguration('facing_angle_rad'),
                'zone_half_length_m': LaunchConfiguration('zone_half_length_m'),
                'use_sim_time': LaunchConfiguration('use_sim_time'),
                'mode': 'driving',
            }.items()),
        Node(
            package='walker_follower',
            executable='follower_node',
            name='walker_follower',
            parameters=[follower_params, {
                'facing_angle_rad': ParameterValue(
                    LaunchConfiguration('facing_angle_rad'), value_type=float),
                'hold_heading': ParameterValue(
                    LaunchConfiguration('hold_heading'), value_type=bool),
                'use_sim_time': ParameterValue(
                    LaunchConfiguration('use_sim_time'), value_type=bool),
            }],
            output='screen',
        ),
    ])
