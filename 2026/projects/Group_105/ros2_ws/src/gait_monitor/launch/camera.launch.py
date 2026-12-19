"""Camera processing on this computer, with an optional local USB camera."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    """Use an existing robot topic by default; start_camera enables a local webcam."""
    params = str(Path(get_package_share_directory('gait_monitor')) / 'config' / 'params.yaml')
    return LaunchDescription([
        DeclareLaunchArgument(
            'start_camera', default_value='false',
            description='start a USB camera plugged into this computer'),
        DeclareLaunchArgument(
            'camera_device', default_value='/dev/video0',
            description='with start_camera:=true, the device of that camera'),
        DeclareLaunchArgument(
            'model', default_value='yolo11n',
            description='pose model that finds the legs, for example yolo11n, yolov8n or lite'),
        DeclareLaunchArgument(
            'algorithm', default_value='foot_motion',
            description='rule that counts the steps: foot_motion or ankle_spread'),
        DeclareLaunchArgument(
            'model_dir', description='absolute path of the folder with the pose models'),
        DeclareLaunchArgument(
            'image_topic', default_value='/camera/image_raw/compressed',
            description="topic of the camera's compressed frames"),
        DeclareLaunchArgument(
            'use_sim_time', default_value='false',
            description='take the time from /clock, for a replay with ros2 bag play --clock'),
        Node(
            package='usb_cam', executable='usb_cam_node_exe', name='usb_cam',
            namespace='camera', parameters=[params, {
                'video_device': LaunchConfiguration('camera_device')}],
            remappings=[('image_raw/compressed', LaunchConfiguration('image_topic'))],
            condition=IfCondition(LaunchConfiguration('start_camera')), output='screen'),
        Node(
            package='gait_monitor', executable='monitor_node', name='gait_monitor',
            parameters=[params, {
                'model': LaunchConfiguration('model'),
                'algorithm': LaunchConfiguration('algorithm'),
                'model_dir': LaunchConfiguration('model_dir'),
                'image_topic': LaunchConfiguration('image_topic'),
                'use_sim_time': ParameterValue(
                    LaunchConfiguration('use_sim_time'), value_type=bool)}], output='screen'),
    ])
