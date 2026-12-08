import math
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import TwistStamped

from lidar_person_detection.clustering import LidarClustering
from lidar_person_detection.human_classifier import HumanClassifier


class LidarPersonFollower(Node):
    """
    Detects a possible person from two leg-like LiDAR clusters and follows
    slowly until the robot is about 1.5 m from the estimated person centre.
    """

    def __init__(self):
        super().__init__("lidar_person_follower")

        self.declare_parameter("target_distance", 1.50)
        self.declare_parameter("distance_tolerance", 0.12)
        self.declare_parameter("max_linear_speed", 0.10)
        self.declare_parameter("max_angular_speed", 0.45)
        self.declare_parameter("scan_timeout", 0.50)

        self.target_distance = float(self.get_parameter("target_distance").value)
        self.distance_tolerance = float(self.get_parameter("distance_tolerance").value)
        self.max_linear_speed = float(self.get_parameter("max_linear_speed").value)
        self.max_angular_speed = float(self.get_parameter("max_angular_speed").value)
        self.scan_timeout = float(self.get_parameter("scan_timeout").value)

        self.clusterer = LidarClustering(distance_threshold=0.15, min_points=3)
        self.classifier = HumanClassifier()
        self.last_scan_time = time.monotonic()

        # TurtleBot3 Burger on this ROS 2 setup subscribes to TwistStamped.
        self.cmd_pub = self.create_publisher(TwistStamped, "/cmd_vel", 10)

        scan_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
            reliability=ReliabilityPolicy.BEST_EFFORT,
        )
        self.scan_sub = self.create_subscription(
            LaserScan, "/scan", self.scan_callback, scan_qos
        )

        self.watchdog = self.create_timer(0.10, self.watchdog_callback)
        self.get_logger().info(
            "LiDAR person follower started. Desired distance: "
            f"{self.target_distance:.2f} m"
        )

    def publish_velocity(self, linear=0.0, angular=0.0):
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "base_link"
        msg.twist.linear.x = float(linear)
        msg.twist.angular.z = float(angular)
        self.cmd_pub.publish(msg)

    def stop_robot(self):
        self.publish_velocity(0.0, 0.0)

    def scan_callback(self, msg):
        self.last_scan_time = time.monotonic()

        points = []
        for index, distance in enumerate(msg.ranges):
            if (not math.isfinite(distance)
                    or distance < max(msg.range_min, 0.12)
                    or distance > min(msg.range_max, 4.0)):
                points.append(None)
                continue

            angle = msg.angle_min + index * msg.angle_increment
            x = distance * math.cos(angle)
            y = distance * math.sin(angle)
            points.append((x, y))

        clusters = self.clusterer.find_clusters(points)
        legs = self.classifier.find_leg_candidates(clusters)
        people = self.classifier.find_people(legs)

        if not people:
            self.stop_robot()
            self.get_logger().info(
                f"No person candidate | points={sum(p is not None for p in points)} "
                f"clusters={len(clusters)} legs={len(legs)} | STOP",
                throttle_duration_sec=1.0,
            )
            return

        # Use nearest geometrically valid pair.
        person = people[0]
        distance = person["distance"]
        bearing = person["bearing"]

        # Positive bearing means target is to the robot's left.
        angular = max(
            -self.max_angular_speed,
            min(self.max_angular_speed, 1.2 * bearing)
        )

        error = distance - self.target_distance

        # Conservative behaviour: move forward only when clearly too far.
        # Stop inside the target band; never reverse toward an uncertain target.
        if error > self.distance_tolerance:
            alignment_factor = max(0.0, 1.0 - abs(bearing) / math.radians(60.0))
            linear = min(self.max_linear_speed, 0.35 * error) * alignment_factor
            if abs(bearing) > math.radians(50.0):
                linear = 0.0
        else:
            linear = 0.0

        self.publish_velocity(linear, angular)

        self.get_logger().info(
            f"Person candidate: distance={distance:.2f} m "
            f"bearing={math.degrees(bearing):.1f} deg "
            f"legs_spacing={person['leg_spacing']:.2f} m "
            f"cmd_linear={linear:.2f} m/s",
            throttle_duration_sec=0.5,
        )

    def watchdog_callback(self):
        if time.monotonic() - self.last_scan_time > self.scan_timeout:
            self.stop_robot()
            self.get_logger().warn(
                "LiDAR scan timeout - stopping robot",
                throttle_duration_sec=1.0,
            )


def main(args=None):
    rclpy.init(args=args)
    node = LidarPersonFollower()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop_robot()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
