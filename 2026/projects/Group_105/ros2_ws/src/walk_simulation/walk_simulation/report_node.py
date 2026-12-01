"""ROS 2 node: when the scenario is done, logs how the run went against the simulator."""

import math

from gait_interfaces.msg import PersonState
from nav_msgs.msg import Odometry
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import String
from walk_simulation.report import Report, table


def stamp_seconds(header):
    return header.stamp.sec + header.stamp.nanosec * 1e-9


class ReportNode(Node):

    def __init__(self):
        super().__init__('simulation_report')
        self._report = Report()
        self._leg = None  # None until the scenario starts
        self.create_subscription(String, '/simulation/leg', self._on_leg, 10)
        self.create_subscription(Odometry, '/simulation/walker', self._on_walker, 10)
        self.create_subscription(Odometry, '/simulation/robot', self._on_robot, 10)
        self.create_subscription(PersonState, '/person/state', self._on_state, 10)

    def _on_leg(self, message):
        if message.data == 'done':
            if self._leg is not None:
                self._log()
                self._report = Report()
                self._leg = None
            return
        self._leg = message.data

    def _on_walker(self, message):
        if self._leg is not None:
            position = message.pose.pose.position
            self._report.add_walker(stamp_seconds(message.header), position.x, position.y,
                                    self._leg)

    def _on_robot(self, message):
        if self._leg is not None:
            pose = message.pose.pose
            yaw = 2 * math.atan2(pose.orientation.z, pose.orientation.w)
            self._report.add_robot(stamp_seconds(message.header), pose.position.x,
                                   pose.position.y, yaw)

    def _on_state(self, message):
        if self._leg is not None:
            self._report.add_state(stamp_seconds(message.header), message.position_m)

    def _log(self):
        try:
            lines = table(self._report.legs())
        except ValueError as error:
            self.get_logger().error(f'No report: {error}')
            return
        self.get_logger().info('\n'.join(['How the run went:', *lines]))


def main(args=None):
    rclpy.init(args=args)
    node = ReportNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass  # stopped with Ctrl+C, or by the launch file
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
