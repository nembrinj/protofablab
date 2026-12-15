#!/usr/bin/env python3
"""Simulated heart rate (no Polar needed): publishes HEART_RATE every second."""

from rclpy.node import Node
from std_msgs.msg import Float32

from adaptive_training_assistance.common import run

HEART_RATE = 70.0  # Simulated value (bpm).


class HeartRateSimNode(Node):
    def __init__(self):
        super().__init__("heart_rate_sim")
        self.heart_rate_pub = self.create_publisher(Float32, "/heart_rate", 10)
        self.create_timer(1.0, self.publish_heart_rate)
        self.get_logger().info(f"Simulated heart rate: {HEART_RATE:.0f} bpm")

    def publish_heart_rate(self):
        self.heart_rate_pub.publish(Float32(data=HEART_RATE))


def main():
    run(HeartRateSimNode)


if __name__ == "__main__":
    main()
