"""
Nav2 on a map, with its speed commands going through drive_guard.

The robot has to stand on the spot given with start (by default home), where
it is then located on the map.
"""

import math
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from drive_to_spot.spots import find_spot, read_spots
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare
import yaml

NODES = ('map_server', 'amcl', 'planner_server', 'controller_server', 'behavior_server',
         'bt_navigator', 'velocity_smoother')


def nav2(context):
    share = Path(get_package_share_directory('drive_to_spot'))
    params = str(share / 'config' / 'nav2.yaml')
    map_dir = share / 'maps' / LaunchConfiguration('map').perform(context)
    start = LaunchConfiguration('start').perform(context)
    spot = find_spot(read_spots(yaml.safe_load((map_dir / 'spots.yaml').read_text())), start)
    sim_time = {'use_sim_time': ParameterValue(
        LaunchConfiguration('use_sim_time'), value_type=bool)}
    own = {
        'map_server': {'yaml_filename': str(map_dir / 'map.yaml')},
        'amcl': {
            'set_initial_pose': True,
            'initial_pose': {'x': spot.x_m, 'y': spot.y_m, 'z': 0.0, 'yaw': spot.yaw_rad},
        },
    }
    # The controller and the recoveries send to the smoother, the smoother to drive_guard,
    # and nothing to /cmd_vel, which would bypass the guard.
    remappings = {
        'controller_server': [('cmd_vel', 'cmd_vel_nav')],
        'behavior_server': [('cmd_vel', 'cmd_vel_nav')],
        'velocity_smoother': [('cmd_vel', 'cmd_vel_nav'),
                              ('cmd_vel_smoothed', '/drive_guard/cmd_vel')],
    }
    packages = {'map_server': 'nav2_map_server', 'controller_server': 'nav2_controller',
                'planner_server': 'nav2_planner', 'behavior_server': 'nav2_behaviors'}
    print(f'Robot starts on {start}: x {spot.x_m:.2f} m, y {spot.y_m:.2f} m, '
          f'{math.degrees(spot.yaw_rad):.0f} degrees')
    return [
        Node(
            package=packages.get(name, f'nav2_{name}'),
            executable=name,
            name=name,
            parameters=[params, sim_time, own.get(name, {})],
            remappings=remappings.get(name, []),
            output='screen',
        )
        for name in NODES
    ] + [
        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager',
            parameters=[sim_time, {'autostart': True, 'node_names': list(NODES)}],
            output='screen',
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            arguments=['-d', PathJoinSubstitution(
                [FindPackageShare('nav2_bringup'), 'rviz', 'nav2_default_view.rviz'])],
            parameters=[sim_time],
            condition=IfCondition(LaunchConfiguration('rviz')),
        ),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time', default_value='false', description='take the time from /clock'),
        # No default: the spots of another map would send the robot to a wrong place.
        DeclareLaunchArgument(
            'map', description='folder in maps/ with map.yaml and spots.yaml, or its full path'),
        DeclareLaunchArgument(
            'start', default_value='home', description='the spot the robot stands on'),
        DeclareLaunchArgument('rviz', default_value='false', description='show the map in RViz'),
        OpaqueFunction(function=nav2),
    ])
