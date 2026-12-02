"""
ROS 2 node, on the robot: speed commands and scans in, the guarded command to the driver out.

Times are taken on arrival, from the robot's monotonic clock, so a wrong or
changed clock on the robot or the laptop does not matter.
"""

from dataclasses import fields
import math
import signal
import time

from drive_guard.guard import DriveGuard, GuardConfig, NO_COMMAND
from geometry_msgs.msg import TwistStamped
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import LaserScan

CHECK_PERIOD_S = 0.05
STOP_SIGNALS = (signal.SIGINT, signal.SIGTERM, signal.SIGHUP)

# Only the newest command, without resending lost ones: after a Wi-Fi stall,
# old commands must not arrive late.
COMMAND_QOS = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)


class GuardNode(Node):

    def __init__(self):
        super().__init__('drive_guard')
        # A wrong parameter raises here and stops the node at start-up.
        config = GuardConfig(**{
            field.name: self.declare_parameter(field.name, field.default).value
            for field in fields(GuardConfig)
        })
        self._guard = DriveGuard(config)
        self._timeout_s = config.command_timeout_s
        self._sent = None  # (linear, angular) last sent to the driver
        self._receivers = 0  # subscribers of /cmd_vel found so far: the driver
        self._reason = ''
        self._publisher = self.create_publisher(TwistStamped, '/cmd_vel', 10)
        self.create_subscription(TwistStamped, '~/cmd_vel', self._on_command, COMMAND_QOS)
        self.create_subscription(LaserScan, '/scan', self._on_scan, qos_profile_sensor_data)
        # Steady: a timer on the robot's clock stands still after that clock is set back.
        self.create_timer(CHECK_PERIOD_S, self._check,
                          clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.get_logger().info(f'Passing {self.resolve_topic_name("~/cmd_vel")} on to /cmd_vel')

    def _on_command(self, message):
        try:
            self._guard.take_command(time.monotonic(), message.twist.linear.x,
                                     message.twist.angular.z)
        except ValueError as error:
            self.get_logger().error(f'Command ignored, stopping: {error}',
                                    throttle_duration_sec=5.0)
        self._send(always=True)

    def _on_scan(self, scan):
        try:
            self._guard.take_scan(time.monotonic(), scan.ranges, scan.angle_min,
                                  scan.angle_increment, scan.range_min, scan.range_max)
        except ValueError as error:
            self.get_logger().error(f'Scan ignored: {error}', throttle_duration_sec=5.0)
        self._send(always=False)

    def _check(self):
        self._send(always=False)

    def _send(self, always):
        """Send the guarded command for each command, when it changes, and to a new receiver."""
        command = self._guard.command(time.monotonic())
        speeds = (command.linear_mps, command.angular_rps)
        # What is sent before the driver has found this guard is lost: after a
        # restart of the guard, its first stop would be, and the driver would
        # keep its last command.
        receivers = self._publisher.get_subscription_count()
        if receivers > self._receivers:
            always = True
        self._receivers = receivers
        if speeds == self._sent and not always:
            return
        was_moving = self._sent not in (None, (0.0, 0.0))
        self._publish(*speeds)
        self._sent = speeds
        if command.reason != self._reason:
            self._log_change(command, was_moving)
        self._reason = command.reason

    def _log_change(self, command, was_moving):
        logger = self.get_logger()
        if command.reason == NO_COMMAND:
            # Normal when nothing drives the robot; worth a warning only
            # when it was moving.
            if was_moving:
                logger.warn(f'Stopped: {NO_COMMAND} for {self._timeout_s} s')
        elif command.reason:
            distance = '' if math.isnan(command.nearest_m) else f', {command.nearest_m:.2f} m'
            logger.warn(f'{"Limited" if command.moving else "Stopped"}: '
                        f'{command.reason}{distance}')
        elif self._reason != NO_COMMAND:
            logger.info('Commands pass unchanged again')

    def _publish(self, linear_mps, angular_rps):
        message = TwistStamped()
        message.header.stamp = self.get_clock().now().to_msg()
        message.twist.linear.x = linear_mps
        message.twist.angular.z = angular_rps
        self._publisher.publish(message)

    def stop_robot(self):
        self._publish(0.0, 0.0)
        self.get_logger().info('Guard stopped, robot stopped')


def _raise_interrupt(*_):
    # Only the first signal may interrupt: a dropped ssh session sends more than
    # one, and the next must not cancel the stop that the first one leads to.
    for number in STOP_SIGNALS:
        signal.signal(number, signal.SIG_IGN)
    raise KeyboardInterrupt


def main(args=None):
    # The node handles the signals itself, so that it can still stop the
    # robot before it ends: on Ctrl+C, a kill, or a dropped ssh session.
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    for number in STOP_SIGNALS:
        signal.signal(number, _raise_interrupt)
    node = GuardNode()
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
