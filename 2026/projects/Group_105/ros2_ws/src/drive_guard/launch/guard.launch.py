"""The drive guard, on the robot, with its settings from config/params.yaml."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    params = Path(get_package_share_directory('drive_guard')) / 'config' / 'params.yaml'
    return LaunchDescription([
        Node(
            package='drive_guard',
            executable='guard_node',
            name='drive_guard',
            parameters=[str(params)],
            output='screen',
            # A guard that dies without its own stop (kill -9, a crash) leaves the
            # driver on its last command. A new guard sends a stop as it starts.
            respawn=True,
        ),
    ])
