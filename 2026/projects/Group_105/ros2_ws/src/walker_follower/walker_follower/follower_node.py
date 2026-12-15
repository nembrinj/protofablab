"""
ROS 2 node: the walker's state and the odometry in, the robot's speed commands out, to drive_guard.

It sends a command for each tracker message while the tracker follows the
walker, and one stop when it no longer does; drive_guard stops the robot
when the commands stop arriving. The heading to hold comes from /odom.

It drives only while the session runs, on the laptop or on the same
computer (/session/running): when it stops or is no longer heard, the robot
stops and waits for the walker to stand beside it again. Without the
session for end_without_session_s, it ends itself, and the launch file
ends the tracker with it (session_watch.py says why).

For RViz it draws where the walker stands to start it, and says when it is
ready (view.py).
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
from rviz_2d_overlay_msgs.msg import OverlayText
from std_msgs.msg import Bool, ColorRGBA
from visualization_msgs.msg import Marker, MarkerArray
from walker_follower import view
from walker_follower.follower import (BESIDE, FollowerConfig, NOT_FOLLOWING, READY, Seen,
                                      UNSEEN, WAITING, WalkerFollower)
from walker_follower.session_watch import SessionWatch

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


class NoSession(Exception):
    """No word from the session for end_without_session_s: the follower ends."""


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
        if not math.isfinite(self._state_timeout_s) or self._state_timeout_s <= 0:
            raise ValueError(
                f'state_timeout_s must be a positive number, got {self._state_timeout_s}')
        # Times from the steady clock (monotonic), as everything the node waits for.
        self._session = SessionWatch(
            self.declare_parameter('session_timeout_s', 3.0).value,
            self.declare_parameter('end_without_session_s', 60.0).value,
            time.monotonic())
        self._hold_heading = config.hold_heading
        # Where the tracker watches across the path, for drawing the start zone;
        # follow.launch.py passes the tracker's own settings.
        strip = {name: self.declare_parameter(name, default).value
                 for name, default in [('path_distance_m', 2.0), ('corridor_half_width_m', 1.5)]}
        for name, value in strip.items():
            if not math.isfinite(value) or value <= 0:
                raise ValueError(f'{name} must be a positive number, got {value}')
        self._zone = view.zone_box(config.start_zone_m, strip['path_distance_m'],
                                   strip['corridor_half_width_m'])
        self._follower = WalkerFollower(config)
        self._state = None
        self._sent = None  # the last (speed, turn) sent
        self._last_message = None  # when the last tracker message arrived, monotonic
        self._heading = None  # (heading, when it arrived, monotonic) from the last odometry
        self._session_was_running = False

        self._publisher = self.create_publisher(TwistStamped, '/drive_guard/cmd_vel', 10)
        self._markers = self.create_publisher(MarkerArray, '~/markers', 10)
        self._panel = self.create_publisher(OverlayText, '~/panel', 10)
        self.create_subscription(PersonState, '/person/state', self._on_state, 10)
        self.create_subscription(Odometry, '/odom', self._on_odometry, qos_profile_sensor_data)
        self.create_subscription(Bool, '/session/running', self._on_session, 10)
        # Steady, as the times it checks: it also runs when the other clock stands still.
        self.create_timer(CHECK_PERIOD_S, self._check_states,
                          clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.get_logger().info(
            'Sending speed commands to /drive_guard/cmd_vel'
            + (', holding the heading from /odom' if self._hold_heading else '')
            + f'; ends after {self._session.end_after_s:.0f} s without the session')

    def _on_odometry(self, odometry):
        self._heading = (yaw_of(odometry.pose.pose.orientation), time.monotonic())

    def _on_session(self, running):
        self._session.heard(running.data, time.monotonic())
        self._check_session()

    def _check_session(self):
        """Stop and wait for the walker again when the session stops; return whether it runs."""
        running = self._session.runs(time.monotonic())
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
            self._show(None, state.header.stamp)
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
        self._show(drive.state, state.header.stamp)

    def _show(self, state, stamp):
        """Draw the start zone and the panel for RViz; neither in states that do not need them."""
        zone = Marker(ns='start_zone', type=Marker.CUBE, action=Marker.ADD)
        zone.header.stamp = stamp
        zone.header.frame_id = view.FRAME
        rgb = view.zone_rgb(state)
        if rgb is None:
            zone.action = Marker.DELETE
        else:
            (zone.pose.position.x, zone.pose.position.y), (zone.scale.x, zone.scale.y) = self._zone
            zone.pose.orientation.w = 1.0
            zone.scale.z = view.ZONE_HEIGHT_M
            zone.color = ColorRGBA(r=rgb[0], g=rgb[1], b=rgb[2], a=view.ZONE_ALPHA)
        self._markers.publish(MarkerArray(markers=[zone]))
        lines = view.panel_lines(state)
        self._panel.publish(OverlayText(
            action=OverlayText.ADD if lines else OverlayText.DELETE,
            width=view.PANEL_WIDTH_PX, height=view.panel_height_px(lines),
            horizontal_alignment=OverlayText.CENTER, vertical_alignment=OverlayText.TOP,
            vertical_distance=view.PANEL_MARGIN_PX,
            bg_color=ColorRGBA(r=0.0, g=0.0, b=0.0, a=0.7),
            fg_color=ColorRGBA(r=1.0, g=1.0, b=1.0, a=1.0),
            text_size=float(view.PANEL_TEXT_PT), text=view.panel_text(lines)))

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
        now = time.monotonic()
        if self._session.gone(now):
            self.get_logger().warn(
                f'Ending: no session for {self._session.silent_s(now):.0f} s (/session/running)')
            raise NoSession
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
    except (KeyboardInterrupt, NoSession):
        pass  # stopped with Ctrl+C, or no session for a minute
    finally:
        # A signal now must not cut short the stop and the clean end.
        for number in STOP_SIGNALS:
            signal.signal(number, signal.SIG_IGN)
        node.stop_robot()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
