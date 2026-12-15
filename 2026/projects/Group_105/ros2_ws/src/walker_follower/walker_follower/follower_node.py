"""
ROS 2 node: the walker's state and the odometry in, the robot's speed commands out, to drive_guard.

It sends a command for each tracker message while the tracker follows the
walker, and one stop when it no longer does; drive_guard stops the robot
when the commands stop arriving. The heading to hold comes from /odom.

It drives only while the session runs, on the laptop or on the same
computer (/session/running): when it stops or is no longer heard, the robot
stops and waits for the walker to stand beside it again.
"""

from dataclasses import fields
import math
import signal
import time

from gait_interfaces.msg import PersonState
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import Bool
from walker_follower.follower import (BESIDE, FollowerConfig, NOT_FOLLOWING, READY, Seen,
                                      UNSEEN, WAITING, WalkerFollower)

CHECK_PERIOD_S = 0.1
HEADING_TIMEOUT_S = 0.5  # older odometry gives no heading: the robot does not turn
STOP_SIGNALS = (signal.SIGINT, signal.SIGTERM, signal.SIGHUP)

STATE_LOGS = {
    NOT_FOLLOWING: 'the tracker does not follow the walker',
    UNSEEN: 'walker not seen',
    WAITING: 'waiting for the walker to stand beside the robot',
    READY: 'ready: walk when you like',
    BESIDE: 'driving beside the walker',
}


def yaw_of(orientation):
    """Return the heading (rad, counter-clockwise) of a quaternion that turns about z."""
    q = orientation
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class FollowerNode(Node):

    def __init__(self):
        super().__init__('walker_follower')
        # A wrong parameter raises here and stops the node at start-up.
        config = FollowerConfig(**{
            field.name: self.declare_parameter(field.name, field.default).value
            for field in fields(FollowerConfig)
        })
        self._state_timeout_s = self.declare_parameter('state_timeout_s', 0.5).value
        self._session_timeout_s = self.declare_parameter('session_timeout_s', 3.0).value
        for name, value in (('state_timeout_s', self._state_timeout_s),
                            ('session_timeout_s', self._session_timeout_s)):
            if not math.isfinite(value) or value <= 0:
                raise ValueError(f'{name} must be a positive number, got {value}')
        self._hold_heading = config.hold_heading
        self._follower = WalkerFollower(config)
        self._state = None
        self._sent = None  # the last (speed, turn) sent
        self._last_message = None  # when the last tracker message arrived, monotonic
        self._heading = None  # (heading, when it arrived, monotonic) from the last odometry
        self._session = None  # (running, when it arrived, monotonic) from the session
        self._session_was_running = False

        self._publisher = self.create_publisher(TwistStamped, '/drive_guard/cmd_vel', 10)
        self.create_subscription(PersonState, '/person/state', self._on_state, 10)
        self.create_subscription(Odometry, '/odom', self._on_odometry, qos_profile_sensor_data)
        self.create_subscription(Bool, '/session/running', self._on_session, 10)
        # Steady, as the times it checks: it also runs when the other clock stands still.
        self.create_timer(CHECK_PERIOD_S, self._check_states,
                          clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.get_logger().info(
            'Sending speed commands to /drive_guard/cmd_vel'
            + (', holding the heading from /odom' if self._hold_heading else ''))

    def _on_odometry(self, odometry):
        self._heading = (yaw_of(odometry.pose.pose.orientation), time.monotonic())

    def _on_session(self, running):
        self._session = (running.data, time.monotonic())
        self._check_session()

    def _session_running(self):
        if self._session is None:
            return False
        running, arrived = self._session
        return running and time.monotonic() - arrived <= self._session_timeout_s

    def _check_session(self):
        """Stop and wait for the walker again when the session stops; return whether it runs."""
        running = self._session_running()
        if running and not self._session_was_running:
            self.get_logger().info('The session runs: following the walker')
        elif not running and self._session_was_running:
            self._follower.restart()
            self._state = None  # so that the log says when it drives again
            if self._sent not in (None, (0.0, 0.0)):
                self._send(0.0)
                self.get_logger().warn('Stopped: the session no longer runs')
            else:
                self.get_logger().info('The session no longer runs')
        self._session_was_running = running
        return running

    def _on_state(self, state):
        self._last_message = time.monotonic()
        if not self._check_session():
            self.get_logger().info('Waiting for the session (/session/running) before driving',
                                   throttle_duration_sec=10.0)
            return
        stamp_s = state.header.stamp.sec + state.header.stamp.nanosec * 1e-9
        heading_rad = math.nan
        if self._heading is not None \
                and self._last_message - self._heading[1] <= HEADING_TIMEOUT_S:
            heading_rad = self._heading[0]
        drive = self._follower.update(Seen(stamp_s, state.following, state.people_count,
                                           state.position_m, state.speed_mps, heading_rad))
        if drive.state != self._state:
            self._log_state(drive.state)
            self._state = drive.state
        if drive.state == BESIDE and self._hold_heading and math.isnan(heading_rad):
            self.get_logger().warn('No odometry: not holding the heading',
                                   throttle_duration_sec=5.0)
        # While the tracker does not follow anybody, one stop is enough: the
        # guard stops the robot when nothing comes.
        if drive.state != NOT_FOLLOWING or self._sent != (0.0, 0.0):
            self._send(drive.speed_mps, drive.turn_rps)

    def _log_state(self, state):
        text = STATE_LOGS[state]
        # A warning only when the robot was driving; otherwise this is a
        # normal wait.
        if self._state == BESIDE and state in (NOT_FOLLOWING, UNSEEN):
            self.get_logger().warn(f'Stopped: {text}')
        else:
            self.get_logger().info(text[0].upper() + text[1:])

    def _check_states(self):
        self._check_session()
        if self._last_message is None:
            self.get_logger().warn('No walker state yet; is lidar_person_tracker running?',
                                   throttle_duration_sec=5.0)
            return
        silent_s = time.monotonic() - self._last_message
        if silent_s > self._state_timeout_s and self._sent not in (None, (0.0, 0.0)):
            self._follower.stop()
            self._send(0.0)
            self._state = None  # so that the log says when it drives on
            self.get_logger().warn(f'Stopped: no walker state for {silent_s:.1f} s')

    def _send(self, speed_mps, turn_rps=0.0):
        message = TwistStamped()
        message.header.stamp = self.get_clock().now().to_msg()
        message.twist.linear.x = speed_mps
        message.twist.angular.z = turn_rps
        self._publisher.publish(message)
        self._sent = (speed_mps, turn_rps)

    def stop_robot(self):
        self._send(0.0)


def _raise_interrupt(*_):
    # Only the first signal may interrupt: the next must not cancel the stop
    # that the first one leads to.
    for number in STOP_SIGNALS:
        signal.signal(number, signal.SIG_IGN)
    raise KeyboardInterrupt


def main(args=None):
    # The node handles the signals itself, so that it can still send a stop
    # before it ends. The guard on the robot stops it too, if that stop is lost.
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    for number in STOP_SIGNALS:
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
