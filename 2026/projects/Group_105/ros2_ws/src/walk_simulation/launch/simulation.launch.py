"""
The robot's side in Gazebo: the room, the robot with its drivers and drive_guard, and a walker.

It takes the place of turtlebot3_bringup and drive_guard on the robot. The
laptop's side is started as with the real robot, with use_sim_time:=true.
It only runs on ROS_DOMAIN_ID 77, never on the robot's, because the
follower's commands would drive the real robot too.
"""

import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction,
                            SetEnvironmentVariable)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from walk_simulation.robot_model import lab_robot

SIMULATION_DOMAIN = '77'
SIM_TIME = {'use_sim_time': True}


def check_domain(context):
    domain = context.environment.get('ROS_DOMAIN_ID', '0')
    if domain != SIMULATION_DOMAIN:
        raise RuntimeError(
            f'The simulation only runs on ROS_DOMAIN_ID {SIMULATION_DOMAIN}, and this terminal '
            f"has {domain}: on the robot's domain its commands would drive the real robot. "
            f'Run "export ROS_DOMAIN_ID={SIMULATION_DOMAIN}" in every terminal first.')


def robot(context):
    tb3 = Path(get_package_share_directory('turtlebot3_gazebo'))
    model = lab_robot((tb3 / 'models' / 'turtlebot3_burger' / 'model.sdf').read_text())
    urdf = (tb3 / 'urdf' / 'turtlebot3_burger.urdf').read_text()
    return [
        Node(
            package='ros_gz_sim',
            executable='create',
            arguments=['-name', 'burger', '-string', model, '-z', '0.01',
                       '-x', LaunchConfiguration('robot_x'), '-y', LaunchConfiguration('robot_y'),
                       '-Y', LaunchConfiguration('robot_yaw')],
            output='screen',
        ),
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            parameters=[SIM_TIME, {'robot_description': urdf}],
            output='screen',
        ),
    ]


def generate_launch_description():
    share = Path(get_package_share_directory('walk_simulation'))
    gazebo = str(Path(get_package_share_directory('ros_gz_sim')) / 'launch' / 'gz_sim.launch.py')
    tb3 = Path(get_package_share_directory('turtlebot3_gazebo'))
    guard = Path(get_package_share_directory('drive_guard')) / 'launch' / 'guard.launch.py'
    scenario = PathJoinSubstitution(
        [str(share), 'config', 'scenarios', [LaunchConfiguration('scenario'), '.yaml']])
    models = os.pathsep.join(
        [str(tb3 / 'models')] + os.environ.get('GZ_SIM_RESOURCE_PATH', '').split(os.pathsep))
    return LaunchDescription([
        OpaqueFunction(function=check_domain),
        DeclareLaunchArgument('gui', default_value='true', description='show the Gazebo window'),
        DeclareLaunchArgument(
            'robot_x', default_value='-2.6',
            description='where the robot starts along the path (m); by default on its spot'),
        DeclareLaunchArgument(
            'robot_y', default_value='-1.3',
            description='where the robot starts across the path (m); the path is at 0'),
        DeclareLaunchArgument(
            'robot_yaw', default_value='0.0',
            description='direction the robot faces (rad); 0 is along the path'),
        DeclareLaunchArgument(
            'scenario', default_value='follow',
            description='what the walker does: a file in config/scenarios, without .yaml'),
        SetEnvironmentVariable('GZ_SIM_RESOURCE_PATH', models),
        # Keeps other simulations on the same network out.
        SetEnvironmentVariable('GZ_PARTITION', 'group105'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(gazebo),
            launch_arguments={
                'gz_args': f'-r -s -v2 {share / "worlds" / "walking_path.sdf"}',
                'on_exit_shutdown': 'true',
            }.items()),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(gazebo),
            launch_arguments={'gz_args': '-g -v2'}.items(),
            condition=IfCondition(LaunchConfiguration('gui'))),
        OpaqueFunction(function=robot),
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            name='gazebo_bridge',
            parameters=[SIM_TIME, {'config_file': str(share / 'config' / 'bridge.yaml')}],
            output='screen',
        ),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(guard))),
        Node(
            package='walk_simulation',
            executable='walker_node',
            name='walker',
            parameters=[SIM_TIME, {'scenario_file': scenario}],
            output='screen',
        ),
        Node(
            package='walk_simulation',
            executable='report_node',
            name='simulation_report',
            parameters=[SIM_TIME],
            output='screen',
        ),
    ])
