"""
Sends the robot to a named spot with Nav2 and waits until it is there.

    ros2 run drive_to_spot go_to_spot simulation start

It ends with 0 when the robot stands on the spot, and with 1 when it does
not. Ctrl+C, a kill, or a closed terminal cancels the drive.
"""

import argparse
import math
from pathlib import Path
import signal
import sys
import time

from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from drive_to_spot.spots import find_spot, quaternion_to_yaw, read_spots, yaw_to_quaternion
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from rclpy.utilities import remove_ros_args
from tf2_ros import Buffer, TransformException, TransformListener
import yaml

COMMANDS = '/drive_guard/cmd_vel'
STOP_SIGNALS = (signal.SIGINT, signal.SIGTERM, signal.SIGHUP)
NAV2_SENDER = 'velocity_smoother'
NAV2_TIMEOUT_S = 20.0
DISCOVERY_S = 1.0  # to find the other nodes that send commands
CANCEL_TIMEOUT_S = 5.0
# After Nav2 is done the robot still rolls a little; its place is checked after this long.
SETTLE_S = 1.5
# Further from the spot than this, the robot does not stand on it.
MAX_OFF_M = 0.2
MAX_OFF_RAD = math.radians(4)


class GoToSpot(Node):

    def __init__(self):
        super().__init__('go_to_spot')
        self._client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self._buffer = Buffer()
        self._listener = TransformListener(self._buffer, self)
        self._sent = None  # the goal sent to Nav2, until the drive has ended

    def go(self, name, spot):
        """Drive to the spot; return whether the robot got there."""
        if not self._client.wait_for_server(timeout_sec=NAV2_TIMEOUT_S):
            self.get_logger().error('Nav2 is not running: no navigate_to_pose server')
            return False
        others = self._other_drivers()
        if others:
            self.get_logger().error(
                f'Not driving: {", ".join(others)} can drive the robot too; stop it first '
                '(walker_follower: stop the session)')
            return False
        self.get_logger().info(
            f'Driving to {name}: x {spot.x_m:.2f} m, y {spot.y_m:.2f} m, '
            f'{math.degrees(spot.yaw_rad):.0f} degrees')
        self._sent = self._client.send_goal_async(NavigateToPose.Goal(pose=self._pose(spot)))
        if not self._wait(self._sent):
            return False
        goal = self._sent.result()
        if not goal.accepted:
            self.get_logger().error('Nav2 refused the goal: is the robot located on the map?')
            return False
        done = goal.get_result_async()
        if not self._wait(done):
            return False
        self._sent = None
        status = done.result().status
        if status != GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().error(
                f'Not reached: Nav2 ended with status {status}, '
                f'error {done.result().result.error_code}')
        on_spot = self._check_place(name, spot)
        return status == GoalStatus.STATUS_SUCCEEDED and on_spot

    def _wait(self, future):
        """Wait for an answer of Nav2; return False when Nav2 has gone."""
        while not future.done():
            rclpy.spin_until_future_complete(self, future, timeout_sec=1.0)
            if not future.done() and not self._client.server_is_ready():
                self._sent = None
                self.get_logger().error('Not reached: Nav2 has gone')
                return False
        return True

    def _other_drivers(self):
        """Return the names of the nodes besides Nav2 that send speed commands to the guard."""
        self._spin(DISCOVERY_S)
        return sorted({publisher.node_name for publisher
                       in self.get_publishers_info_by_topic(COMMANDS)} - {NAV2_SENDER})

    def _spin(self, duration_s):
        until = time.monotonic() + duration_s
        while time.monotonic() < until:
            rclpy.spin_once(self, timeout_sec=0.1)

    def cancel(self):
        """Cancel the drive, if one is running."""
        if self._sent is None:
            return
        rclpy.spin_until_future_complete(self, self._sent, timeout_sec=CANCEL_TIMEOUT_S)
        if self._sent.done():
            if not self._sent.result().accepted:
                return
            cancelled = self._sent.result().cancel_goal_async()
            rclpy.spin_until_future_complete(self, cancelled, timeout_sec=CANCEL_TIMEOUT_S)
            if cancelled.done():
                self.get_logger().warn('Drive cancelled')
                return
        self.get_logger().error('Nav2 did not answer the cancel: the robot may drive on')

    @staticmethod
    def _pose(spot):
        pose = PoseStamped()
        pose.header.frame_id = 'map'  # no time: the newest transform
        pose.pose.position.x, pose.pose.position.y = spot.x_m, spot.y_m
        pose.pose.orientation.z, pose.pose.orientation.w = yaw_to_quaternion(spot.yaw_rad)
        return pose

    def _check_place(self, name, spot):
        """Wait until the robot has settled; return whether it stands on the spot."""
        self._spin(SETTLE_S)
        try:
            place = self._buffer.lookup_transform('map', 'base_footprint', Time()).transform
        except TransformException as error:
            self.get_logger().error(f'Where the robot stands is not known: {error}')
            return False
        distance, turn = spot.off_by(
            place.translation.x, place.translation.y,
            quaternion_to_yaw(place.rotation.z, place.rotation.w))
        text = (f'{distance:.2f} m and {math.degrees(turn):.1f} degrees from {name}, '
                'as the robot sees it')
        if distance > MAX_OFF_M or turn > MAX_OFF_RAD:
            self.get_logger().error(f'Not on the spot: {text}')
            return False
        self.get_logger().info(text)
        return True


def _raise_interrupt(*_):
    # Only the first signal may interrupt: the next must not cut off the cancel.
    for number in STOP_SIGNALS:
        signal.signal(number, signal.SIG_IGN)
    raise KeyboardInterrupt


def main(args=None):
    maps = Path(get_package_share_directory('drive_to_spot')) / 'maps'
    parser = argparse.ArgumentParser(description='Send the robot to a named spot with Nav2.')
    parser.add_argument('map', help='the map Nav2 runs on: a folder in maps/, or its full path')
    parser.add_argument('spot', help='a name in the spots.yaml of the map')
    options = parser.parse_args(remove_ros_args(args or sys.argv)[1:])
    try:
        spots = read_spots(yaml.safe_load((maps / options.map / 'spots.yaml').read_text()))
        spot = find_spot(spots, options.spot)
    except (OSError, ValueError, yaml.YAMLError) as error:
        sys.exit(f'go_to_spot: {error}')

    # The signals are handled here, so that a cancel still reaches Nav2.
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    for number in STOP_SIGNALS:
        signal.signal(number, _raise_interrupt)
    node = GoToSpot()
    try:
        reached = node.go(options.spot, spot)
    except KeyboardInterrupt:
        node.cancel()
        reached = False
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    sys.exit(0 if reached else 1)


if __name__ == '__main__':
    main()
