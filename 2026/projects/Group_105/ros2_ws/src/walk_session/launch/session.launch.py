"""
Everything on one processing computer: tracker, camera, session, reporter, speaker.

With rviz:=true, RViz shows the scan and what the tracker and the session see.
With follow:=true, the tracker follows the walker in driving mode, and walker_follower
drives the robot beside them, through drive_guard on the robot.
"""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def share(package):
    return Path(get_package_share_directory(package))


def generate_launch_description():
    session_params = str(share('walk_session') / 'config' / 'params.yaml')
    reporter_params = str(share('session_reporter') / 'config' / 'params.yaml')
    rviz_config = str(share('walk_session') / 'rviz' / 'session.rviz')
    follower_params = str(share('walker_follower') / 'config' / 'params.yaml')
    follow = LaunchConfiguration('follow')
    facing_angle_rad = ParameterValue(LaunchConfiguration('facing_angle_rad'), value_type=float)
    # Given to each node, not with SetParameter: that makes the values of the
    # params.yaml files win over the launch arguments, without an error.
    sim_time = {'use_sim_time': ParameterValue(
        LaunchConfiguration('use_sim_time'), value_type=bool)}
    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time', default_value='false',
            description='take the time from /clock, for a replay with ros2 bag play --clock'),
        DeclareLaunchArgument('with_camera', default_value='false'),
        DeclareLaunchArgument(
            'dashboard_start', default_value='false',
            description='wait for Start measurement in the local Grafana dashboard'),
        DeclareLaunchArgument(
            'camera_preview', default_value='false',
            description='serve the live pose preview to browsers on this computer'),
        DeclareLaunchArgument('require_camera', default_value='false'),
        DeclareLaunchArgument('camera_min_coverage', default_value='0.9'),
        DeclareLaunchArgument('zone_half_length_m', default_value='2.5'),
        DeclareLaunchArgument('zone_edge_m', default_value='1.8'),
        DeclareLaunchArgument('start_camera', default_value='false'),
        DeclareLaunchArgument('camera_device', default_value='/dev/video0'),
        DeclareLaunchArgument(
            'camera_model', default_value='yolov8n',
            description='pose model: yolov8n (default), yolo11n, lite, full or heavy'),
        DeclareLaunchArgument('model_dir', default_value=''),
        DeclareLaunchArgument('image_topic', default_value='/camera/image_raw/compressed'),
        DeclareLaunchArgument(
            'broker_host', default_value='localhost',
            description='computer that runs the dashboard and its MQTT broker'),
        DeclareLaunchArgument(
            'speak_on_laptop', default_value='true',
            description='speak the cues on this computer'),
        DeclareLaunchArgument(
            'rviz', default_value='false',
            description='show the scan, the tracker and the session in RViz'),
        DeclareLaunchArgument(
            'facing_angle_rad', default_value='0.0',
            description='direction of the walking path in the scan, for the tracker'),
        DeclareLaunchArgument(
            'follow', default_value='false',
            description='drive the robot beside the walker; needs drive_guard on the robot '
                        'and the path at its side (facing_angle_rad 1.5708 or -1.5708)'),
        IncludeLaunchDescription(
            # Looked up only with the camera, so that the LiDAR runs without it.
            PythonLaunchDescriptionSource(PathJoinSubstitution(
                [FindPackageShare('gait_monitor'), 'launch', 'camera.launch.py'])),
            launch_arguments={
                'start_camera': LaunchConfiguration('start_camera'),
                'camera_device': LaunchConfiguration('camera_device'),
                'model': LaunchConfiguration('camera_model'),
                'model_dir': LaunchConfiguration('model_dir'),
                'image_topic': LaunchConfiguration('image_topic'),
                'preview': LaunchConfiguration('camera_preview'),
                'use_sim_time': LaunchConfiguration('use_sim_time'),
            }.items(),
            condition=IfCondition(LaunchConfiguration('with_camera')),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                str(share('lidar_person_tracker') / 'launch' / 'tracker.launch.py')),
            launch_arguments={
                'facing_angle_rad': LaunchConfiguration('facing_angle_rad'),
                'zone_half_length_m': LaunchConfiguration('zone_half_length_m'),
                'use_sim_time': LaunchConfiguration('use_sim_time'),
                # The values that IfCondition takes as true, for walker_follower below.
                'mode': PythonExpression(
                    ["'driving' if '", follow, "'.lower() in ('true', '1') else 'static'"]),
            }.items()),
        Node(
            package='walker_follower',
            executable='follower_node',
            name='walker_follower',
            parameters=[follower_params, sim_time, {'facing_angle_rad': facing_angle_rad}],
            output='screen',
            condition=IfCondition(follow),
        ),
        Node(
            package='walk_session',
            executable='session_node',
            name='walk_session',
            parameters=[session_params, sim_time, {
                'dashboard_start': ParameterValue(
                    LaunchConfiguration('dashboard_start'), value_type=bool),
                'camera_enabled': ParameterValue(
                    LaunchConfiguration('with_camera'), value_type=bool),
                'require_camera': ParameterValue(
                    LaunchConfiguration('require_camera'), value_type=bool),
                'camera_min_coverage': ParameterValue(
                    LaunchConfiguration('camera_min_coverage'), value_type=float),
                'zone_edge_m': ParameterValue(
                    LaunchConfiguration('zone_edge_m'), value_type=float),
            }],
            output='screen',
        ),
        Node(
            package='walk_session',
            executable='cue_speaker',
            name='cue_speaker',
            parameters=[session_params, sim_time],
            output='screen',
            condition=IfCondition(LaunchConfiguration('speak_on_laptop')),
        ),
        Node(
            package='session_reporter',
            executable='reporter_node',
            name='session_reporter',
            parameters=[reporter_params, sim_time,
                        {'broker_host': LaunchConfiguration('broker_host')}],
            output='screen',
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            arguments=['-d', rviz_config],
            parameters=[sim_time],
            condition=IfCondition(LaunchConfiguration('rviz')),
        ),
    ])
