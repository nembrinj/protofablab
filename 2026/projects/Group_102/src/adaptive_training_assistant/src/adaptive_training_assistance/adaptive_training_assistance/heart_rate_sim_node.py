#!/usr/bin/env python3
"""Simulated heart rate, for testing without the Polar chest strap.

Publishes the heart rate once per second on /heart_rate (the same topic as
the real sensor). It starts at START_HEART_RATE and rises by RISE_PER_SECOND
every second. Change the two values below and rebuild.

Output: /heart_rate (Float32, bpm)
"""

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import Float32

START_HEART_RATE = 75.0  # bpm at the start.
RISE_PER_SECOND = 0.5  # bpm added every second.


class HeartRateSimNode(Node):
    def __init__(self):
        super().__init__("heart_rate_sim")
        self.heart_rate = START_HEART_RATE
        self.heart_rate_pub = self.create_publisher(Float32, "/heart_rate", 10)
        self.create_timer(1.0, self.publish_heart_rate)

    def publish_heart_rate(self):
        self.heart_rate_pub.publish(Float32(data=float(round(self.heart_rate))))
        self.get_logger().info(f"Heart rate: {self.heart_rate:.0f} bpm")
        self.heart_rate += RISE_PER_SECOND


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = HeartRateSimNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):  # Ctrl+C
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
