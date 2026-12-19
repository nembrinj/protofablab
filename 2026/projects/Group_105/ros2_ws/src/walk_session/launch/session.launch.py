"""
The session on the processing computer: tracker, camera, session, reporter, speaker.

With rviz:=true, RViz shows the scan and what the tracker and the session see:
view:=full to run a session, view:=demo for an audience (rviz/*.rviz).
With follow:=true, the tracker follows the walker in driving mode, and walker_follower
drives the robot beside them, through drive_guard on the robot (follow.launch.py);
when the follower ends, everything here ends with it.
With on_robot:=true, the tracker and the follower run on the robot instead, and
neither starts here. With redraw:=true as well, for a replay of a recording
without their drawings, they run here only to draw: what they work out and send
goes to topics nobody reads.
"""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, GroupAction, IncludeLaunchDescription,
                            OpaqueFunction)
from launch.conditions import evaluate_condition_expression, IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (AndSubstitution, LaunchConfiguration, NotSubstitution,
                                  OrSubstitution, PathJoinSubstitution)
from launch_ros.actions import Node, SetRemap
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare
from walk_session.rviz_views import rviz_config, VIEWS


def share(package):
    return Path(get_package_share_directory(package))


# Where the tracker and the follower drawing a replay send what they work out:
# the session reads the robot's /person/state from the recording, and nothing
# may take their speed commands.
REDRAWN = {'/person/state': '/redraw/person/state',
           '/drive_guard/cmd_vel': '/redraw/drive_guard/cmd_vel'}


def follow_launch(**condition):
    """Include walker_follower's follow.launch.py: the tracker in driving mode and the follower."""
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            str(share('walker_follower') / 'launch' / 'follow.launch.py')),
        launch_arguments={
            'facing_angle_rad': LaunchConfiguration('facing_angle_rad'),
            'hold_heading': LaunchConfiguration('hold_heading'),
            'zone_half_length_m': LaunchConfiguration('zone_half_length_m'),
            'use_sim_time': LaunchConfiguration('use_sim_time'),
        }.items(),
        **condition)


def rviz(context, sim_time):
    """Start RViz with the view and the camera the launch arguments ask for."""
    config = rviz_config(
        share('walk_session') / 'rviz', LaunchConfiguration('view').perform(context),
        evaluate_condition_expression(context, [LaunchConfiguration('rviz_camera')]))
    return [Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', str(config)],
        parameters=[sim_time],
    )]


def generate_launch_description():
    session_params = str(share('walk_session') / 'config' / 'params.yaml')
    reporter_params = str(share('session_reporter') / 'config' / 'params.yaml')
    follow = LaunchConfiguration('follow')
    on_robot = LaunchConfiguration('on_robot')
    # Given to each node, not with SetParameter: that makes the values of the
    # params.yaml files win over the launch arguments, without an error.
    sim_time = {'use_sim_time': ParameterValue(
        LaunchConfiguration('use_sim_time'), value_type=bool)}
    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time', default_value='false',
            description='take the time from /clock, for a replay with ros2 bag play --clock'),
        DeclareLaunchArgument(
            'with_camera', default_value='false',
            description="count steps in the camera's frames too (gait_monitor); needs model_dir"),
        DeclareLaunchArgument(
            'require_camera', default_value='false',
            description='with the camera, pause the session while it does not see the legs'),
        DeclareLaunchArgument(
            'camera_min_coverage', default_value='0.5',
            description='part of a walk in which the camera must have seen the legs for its '
                        'count to be used'),
        DeclareLaunchArgument(
            'zone_half_length_m', default_value='2.5',
            description='how far along the path the tracker watches, to each side of the robot; '
                        'with on_robot:=true it is set there, with follow.launch.py'),
        DeclareLaunchArgument(
            'zone_edge_m', default_value='1.8',
            description='a walker lost further from the robot than this has left the zone; '
                        'nearer, the walk is not measured'),
        DeclareLaunchArgument(
            'start_camera', default_value='false',
            description='start a USB camera plugged into this computer'),
        DeclareLaunchArgument(
            'camera_device', default_value='/dev/video0',
            description='with start_camera:=true, the device of that camera'),
        DeclareLaunchArgument(
            'camera_model', default_value='yolo11n',
            description='pose model that finds the legs, for example yolo11n, yolov8n or lite'),
        DeclareLaunchArgument(
            'camera_algorithm', default_value='foot_motion',
            description="rule that counts the camera's steps: foot_motion or ankle_spread"),
        DeclareLaunchArgument(
            'model_dir', default_value='',
            description='with the camera, the absolute path of the folder with the pose models'),
        DeclareLaunchArgument(
            'image_topic', default_value='/camera/image_raw/compressed',
            description="topic of the camera's compressed frames"),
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
            'view', default_value='full', choices=list(VIEWS),
            description="RViz's view: full, to run a session; demo, for an audience, "
                        'with the camera beside the map, without the grid and the start box'),
        DeclareLaunchArgument(
            'rviz_camera', default_value='false',
            description="show the camera's frames in the full view too; each viewer gets "
                        'its own copy of them over the Wi-Fi'),
        DeclareLaunchArgument(
            'facing_angle_rad', default_value='0.0',
            description='direction of the walking path in the scan, for the tracker; with '
                        'on_robot:=true it is set there, with follow.launch.py'),
        DeclareLaunchArgument(
            'follow', default_value='false',
            description='drive the robot beside the walker; needs drive_guard on the robot '
                        'and the path at its side (facing_angle_rad 1.5708 or -1.5708)'),
        DeclareLaunchArgument(
            'hold_heading', default_value='true',
            description="with follow:=true, turn the robot back to the path's direction "
                        'while it follows'),
        DeclareLaunchArgument(
            'on_robot', default_value='false',
            description='the tracker, and with follow:=true the follower, run on the robot '
                        '(walker_follower follow.launch.py there); start neither here'),
        DeclareLaunchArgument(
            'redraw', default_value='false',
            description='with on_robot:=true, for a replay of a recording without their '
                        'drawings: run the tracker and the follower here only to draw; their '
                        f"walker state and speed commands go to {', '.join(REDRAWN.values())}"),
        IncludeLaunchDescription(
            # Looked up only with the camera, so that the LiDAR runs without it.
            PythonLaunchDescriptionSource(PathJoinSubstitution(
                [FindPackageShare('gait_monitor'), 'launch', 'camera.launch.py'])),
            launch_arguments={
                'start_camera': LaunchConfiguration('start_camera'),
                'camera_device': LaunchConfiguration('camera_device'),
                'model': LaunchConfiguration('camera_model'),
                'algorithm': LaunchConfiguration('camera_algorithm'),
                'model_dir': LaunchConfiguration('model_dir'),
                'image_topic': LaunchConfiguration('image_topic'),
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
                'mode': 'static',
            }.items(),
            condition=IfCondition(NotSubstitution(OrSubstitution(follow, on_robot)))),
        follow_launch(condition=IfCondition(AndSubstitution(follow, NotSubstitution(on_robot)))),
        GroupAction(
            [SetRemap(src=topic, dst=redrawn) for topic, redrawn in REDRAWN.items()]
            + [follow_launch()],
            scoped=True,
            condition=IfCondition(AndSubstitution(on_robot, LaunchConfiguration('redraw')))),
        Node(
            package='walk_session',
            executable='session_node',
            name='walk_session',
            parameters=[session_params, sim_time, {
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
        OpaqueFunction(function=rviz, args=[sim_time],
                       condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
