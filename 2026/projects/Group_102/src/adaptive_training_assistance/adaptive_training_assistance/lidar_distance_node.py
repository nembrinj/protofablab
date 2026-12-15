"""Measure the distance to the person with the LiDAR (robot_base drives).

Leg detection from lidar_person_detection: points -> clusters -> legs ->
pairs of legs = people. The pair in the camera's direction is used, so
chairs and tables are ignored.

Inputs:  /scan, /person/position
Outputs: /person/lidar_distance (metres, -1 = no person)
"""

import math
import time

from lidar_person_detection.clustering import LidarClustering
from lidar_person_detection.human_classifier import HumanClassifier
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float32

from adaptive_training_assistance.common import SENSOR_QOS, run
from adaptive_training_assistant_msgs.msg import PersonPosition

SEARCH_HALF_ANGLE_DEG = 35.0  # Legs only within ±35° (camera view 60° + margin).
MIN_RANGE_M = 0.12  # Closer points are ignored (robot parts, noise).
MAX_RANGE_M = 4.0  # Farther points are ignored.

CAMERA_HFOV_DEG = 60.0  # Camera view, to turn image x into a direction.
CAMERA_DIRECTION = -1.0  # Right in the image = negative (right) angle.
MATCH_TOLERANCE_DEG = 15.0  # Legs further from the camera's direction are ignored.
CAMERA_TIMEOUT_SECONDS = 0.75  # Older camera position: take the nearest legs.


class LidarDistanceNode(Node):
    def __init__(self):
        super().__init__("lidar_distance")

        self.clusterer = LidarClustering(distance_threshold=0.15, min_points=3)
        self.classifier = HumanClassifier()
        self.classifier.max_abs_bearing = math.radians(SEARCH_HALF_ANGLE_DEG)

        self.position = None
        self.last_position_time = None

        self.distance_pub = self.create_publisher(Float32, "/person/lidar_distance", 10)
        self.create_subscription(LaserScan, "/scan", self.scan_callback, SENSOR_QOS)
        self.create_subscription(
            PersonPosition, "/person/position", self.position_callback, 10
        )
        self.get_logger().info("LiDAR distance started")

    def position_callback(self, msg):
        self.position = msg
        self.last_position_time = time.monotonic()

    def camera_bearing(self):
        """Direction of the person according to the camera (radians), or None."""
        if (
            self.last_position_time is None
            or time.monotonic() - self.last_position_time > CAMERA_TIMEOUT_SECONDS
            or not self.position.person_detected
        ):
            return None
        offset = self.position.tracking_x - 0.5  # -0.5 .. 0.5 of the image width
        return CAMERA_DIRECTION * offset * math.radians(CAMERA_HFOV_DEG)

    def scan_callback(self, msg):
        points = []
        for index, distance in enumerate(msg.ranges):
            if (
                not math.isfinite(distance)
                or distance < max(msg.range_min, MIN_RANGE_M)
                or distance > min(msg.range_max, MAX_RANGE_M)
            ):
                points.append(None)  # Invalid beam: splits the clusters.
                continue
            angle = msg.angle_min + index * msg.angle_increment
            points.append((distance * math.cos(angle), distance * math.sin(angle)))

        clusters = self.clusterer.find_clusters(points)
        legs = self.classifier.find_leg_candidates(clusters)
        people = self.classifier.find_people(legs)  # Sorted, nearest first.

        person = None
        bearing = self.camera_bearing()
        if bearing is None:
            person = people[0] if people else None
        elif people:
            best = min(people, key=lambda p: abs(p["bearing"] - bearing))
            if abs(best["bearing"] - bearing) <= math.radians(MATCH_TOLERANCE_DEG):
                person = best

        distance = -1.0 if person is None else person["distance"]
        self.distance_pub.publish(Float32(data=float(distance)))


def main():
    run(LidarDistanceNode)


if __name__ == "__main__":
    main()
