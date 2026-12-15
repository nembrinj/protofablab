"""
The side of the robot the walking path was on in a demo's recording: left or right.

    python3 path_side.py <recording folder>

The robot's tracker places its walking_path frame on the LiDAR's, turned by the
path's direction plus 90 degrees (lidar_person_tracker, view.frame_yaw), and the
recording keeps that in /tf_static. demo.sh --replay asks for it to draw what the
tracker and the follower saw, when the recording does not have their drawings.
Exits with 1, and says why, when the recording has no such frame. Needs ROS.
"""

import math
import sys

from rclpy.serialization import deserialize_message
import rosbag2_py
from tf2_msgs.msg import TFMessage

SIDES = {'left': math.pi / 2, 'right': -math.pi / 2}


def side_of(rotation):
    """Return left or right for the walking_path frame's rotation, or None for another."""
    facing = 2 * math.atan2(rotation.z, rotation.w) - math.pi / 2
    for side, angle in SIDES.items():
        if abs(math.remainder(facing - angle, 2 * math.pi)) < 0.01:
            return side
    return None


def recorded_side(folder):
    """Return the side in the recording's /tf_static, or None if it is not there."""
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(folder), storage_id=''),
                rosbag2_py.ConverterOptions('', ''))
    reader.set_filter(rosbag2_py.StorageFilter(topics=['/tf_static']))
    while reader.has_next():
        _, data, _ = reader.read_next()
        for transform in deserialize_message(data, TFMessage).transforms:
            if transform.child_frame_id == 'walking_path':
                return side_of(transform.transform.rotation)
    return None


def main():
    if len(sys.argv) != 2:
        sys.exit(__doc__)
    side = recorded_side(sys.argv[1])
    if side is None:
        sys.exit(f"No path at the robot's left or right in {sys.argv[1]}: "
                 'give the side, demo.sh --replay <recording> left or right.')
    print(side)


if __name__ == '__main__':
    main()
