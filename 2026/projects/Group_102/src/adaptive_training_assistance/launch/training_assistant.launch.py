from launch import LaunchDescription
from launch_ros.actions import Node

NODES = [
    "person_detection",
    "servo_tilt",
    "robot_base",
    "lidar_distance",
    "exercise_counter",
    "gesture",
    "training_logic",
    "heart_rate",
]


def generate_launch_description():
    return LaunchDescription(
        [
            Node(
                package="adaptive_training_assistance", executable=name, output="screen"
            )
            for name in NODES
        ]
    )
