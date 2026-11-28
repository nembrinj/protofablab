"""
ROS 2 node: the walker's state in, the robot's speed commands out, to drive_guard on the robot.

It sends a command for each tracker message while the tracker follows the
walker, and one stop when it no longer does; drive_guard stops the robot
when the commands stop arriving.
"""

from dataclasses import fields
import signal
import time

from gait_interfaces.msg import PersonState
from geometry_msgs.msg import TwistStamped
import rclpy
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from walker_follower.follower import (BESIDE, FollowerConfig, NOT_FOLLOWING, Seen, UNSEEN,
                                      WAITING, WalkerFollower)

CHECK_PERIOD_S = 0.1

STATE_LOGS = {
    NOT_FOLLOWING: 'the tracker does not follow the walker',
    UNSEEN: 'walker not seen',
    WAITING: 'waiting for the walker to walk',
    BESIDE: 'driving beside the walker',
}


class FollowerNode(Node):

    def __init__(self):
        super().__init__('walker_follower')
        # A wrong parameter raises here and stops the node at start-up.
        config = FollowerConfig(**{
            field.name: self.declare_parameter(field.name, field.default).value
            for field in fields(FollowerConfig)
        })
        self._state_timeout_s = self.declare_parameter('state_timeout_s', 0.5).value
        self._follower = WalkerFollower(config)
        self._state = None
        self._sent_mps = None  # the last speed sent
        self._last_message = None  # when the last tracker message arrived, monotonic

        self._publisher = self.create_publisher(TwistStamped, '/drive_guard/cmd_vel', 10)
        self.create_subscription(PersonState, '/person/state', self._on_state, 10)
        self.create_timer(CHECK_PERIOD_S, self._check_states)
        self.get_logger().info('Sending speed commands to /drive_guard/cmd_vel')

    def _on_state(self, state):
        self._last_message = time.monotonic()
        stamp_s = state.header.stamp.sec + state.header.stamp.nanosec * 1e-9
        drive = self._follower.update(Seen(stamp_s, state.following, state.people_count,
                                           state.position_m, state.speed_mps))
        if drive.state != self._state:
            self._log_state(drive.state)
            self._state = drive.state
        # While the tracker does not follow anybody, one stop is enough: the
        # guard stops the robot when nothing comes.
        if drive.state != NOT_FOLLOWING or self._sent_mps != 0.0:
            self._send(drive.speed_mps)

    def _log_state(self, state):
        text = STATE_LOGS[state]
        # A warning only when the robot was driving; otherwise this is a
        # normal wait.
        if self._state == BESIDE and state in (NOT_FOLLOWING, UNSEEN):
            self.get_logger().warn(f'Stopped: {text}')
        else:
            self.get_logger().info(text[0].upper() + text[1:])

    def _check_states(self):
        if self._last_message is None:
            self.get_logger().warn('No walker state yet; is lidar_person_tracker running?',
                                   throttle_duration_sec=5.0)
            return
        silent_s = time.monotonic() - self._last_message
        if silent_s > self._state_timeout_s and self._sent_mps not in (None, 0.0):
            self._follower.stop()
            self._send(0.0)
            self.get_logger().warn(f'Stopped: no walker state for {silent_s:.1f} s')

    def _send(self, speed_mps):
        message = TwistStamped()
        message.header.stamp = self.get_clock().now().to_msg()
        message.twist.linear.x = speed_mps
        self._publisher.publish(message)
        self._sent_mps = speed_mps

    def stop_robot(self):
        self._send(0.0)


def _raise_interrupt(*_):
    raise KeyboardInterrupt


def main(args=None):
    # The node handles the signals itself, so that it can still send a stop
    # before it ends. The guard on the robot stops it too, if that stop is lost.
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    for number in (signal.SIGTERM, signal.SIGHUP):
        signal.signal(number, _raise_interrupt)
    node = FollowerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop_robot()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
