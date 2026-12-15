#!/usr/bin/env python3
"""Turn and drive the robot so the person is centred and about 1.3 m away.

States:
  SCAN    robot still, servo_tilt sweeps the camera up/down
  ROTATE  robot turns ~30° further round (a full circle in ~12 steps)
  TRACK   person visible: turn to centre them, then drive to 1.3 m
          (the camera centres, the LiDAR measures the distance)

Inputs:  /person/position, /odom, /training/status,
         /training/enable (Start/Stop: forget the person, search anew),
         /servo/aligned, /servo/scan_complete (from servo_tilt),
         /person/lidar_distance (from lidar_distance)
Outputs: /cmd_vel (wheels), /person/ready,
         /servo/search_enable (to servo_tilt: "sweep now")
"""

import math
import time

from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import Bool, Float32, String

from adaptive_training_assistance.common import LATCHED_QOS, PersonConfirmation, run
from adaptive_training_assistant_msgs.msg import PersonPosition

CONTROL_PERIOD = 0.05  # Control loop every 50 ms.
CAMERA_TIMEOUT_SECONDS = 0.75  # No position this long = camera stopped.
ODOM_TIMEOUT_SECONDS = 0.5  # No odometry this long = stop (safety).
PERSON_LOST_SECONDS = 2.0  # Lost this long = start searching.
READY_ON_SECONDS = 0.5  # Centred + at distance this long = ready.

# Training states.
FROZEN_STATUSES = {"WAITING", "READY", "IN_PROGRESS", "FINISHED"}  # Wheels stay still.
NO_SEARCH_STATUSES = {"IN_PROGRESS", "FINISHED"}  # Never search.

# Search.
SEARCH_STEP = 0.5  # Turn ~30° after each sweep.
ROTATION_SPEED = 0.20  # Search turning speed (rad/s).
ROTATION_TOLERANCE = 0.04  # Close enough to the target heading.

# Centring (camera).
CENTRE_TOLERANCE = 0.05  # Shoulders this close to the centre = centred.
DRIVE_CENTRE_TOLERANCE = 0.15  # Roughly in front: may drive.
DRIVE_CENTRE_TOLERANCE_Y = 0.15  # Shoulders roughly centred vertically: may drive.
CENTRE_SPEED = 0.05  # Centring turning speed (rad/s), slow.
ANGULAR_DIRECTION = -1.0  # Person on the right = turn right.

# Distance (LiDAR).
TARGET_DISTANCE_M = 1.3  # Stop this far from the person.
DISTANCE_TOLERANCE_M = 0.15  # ±15 cm is close enough.
LINEAR_SPEED = 0.05  # Driving speed (m/s), slow.
LIDAR_TIMEOUT_SECONDS = 0.5  # Older reading = distance unknown, only turn.


def normalize_angle(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def quaternion_to_yaw(q):
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    )


class RobotBaseNode(Node):
    def __init__(self):
        super().__init__("robot_base")

        self.state = "SCAN"
        self.target_yaw = None  # Heading to turn to (ROTATE).

        self.yaw = None
        self.last_odom_time = None
        self.position = None
        self.last_position_time = None
        self.last_seen_time = None  # Last time the person was visible.
        self.person = PersonConfirmation()  # Possible or confirmed person.
        self.training_status = None
        self.servo_aligned = False
        self.scan_complete = False
        self.sweeping = None
        self.ready = None
        self.ready_since = None  # Since when the person has looked ready.
        self.lidar_distance = None
        self.last_lidar_time = None

        self.cmd_pub = self.create_publisher(TwistStamped, "/cmd_vel", 10)
        self.ready_pub = self.create_publisher(Bool, "/person/ready", LATCHED_QOS)
        self.sweep_pub = self.create_publisher(
            Bool, "/servo/search_enable", LATCHED_QOS
        )

        self.create_subscription(
            PersonPosition, "/person/position", self.position_callback, 10
        )
        self.create_subscription(Odometry, "/odom", self.odom_callback, 10)
        self.create_subscription(
            String, "/training/status", self.status_callback, LATCHED_QOS
        )
        self.create_subscription(
            Bool, "/servo/aligned", self.aligned_callback, LATCHED_QOS
        )
        self.create_subscription(
            Bool, "/servo/scan_complete", self.scan_callback, LATCHED_QOS
        )
        self.create_subscription(
            Float32, "/person/lidar_distance", self.lidar_callback, 10
        )
        self.create_subscription(
            Bool, "/training/enable", self.enable_callback, LATCHED_QOS
        )
        self.create_timer(CONTROL_PERIOD, self.control_loop)

        self.drive(0.0)
        self.set_ready(False)
        self.set_sweep(False)
        self.get_logger().info("Robot base started")

    # --- Inputs -----------------------------------------------------------

    def position_callback(self, msg):
        self.position = msg
        self.last_position_time = time.monotonic()
        if msg.person_detected:
            self.person.seen(self.last_position_time)

    def odom_callback(self, msg):
        self.yaw = quaternion_to_yaw(msg.pose.pose.orientation)
        self.last_odom_time = time.monotonic()

    def status_callback(self, msg):
        self.training_status = msg.data

    def enable_callback(self, msg):
        """Start/Stop: forget the person, search anew."""
        self.person = PersonConfirmation()
        self.last_seen_time = None
        self.state = "SCAN"
        self.scan_complete = False
        self.set_sweep(False)
        self.set_ready(False)

    def aligned_callback(self, msg):
        self.servo_aligned = msg.data

    def scan_callback(self, msg):
        self.scan_complete = msg.data

    def lidar_callback(self, msg):
        self.lidar_distance = msg.data if msg.data > 0.0 else None
        self.last_lidar_time = time.monotonic()

    # --- Outputs ----------------------------------------------------------

    def drive(self, angular_z, linear_x=0.0):
        """Send a wheel command (zero in frozen or unknown states)."""
        if self.training_status is None or self.training_status in FROZEN_STATUSES:
            angular_z, linear_x = 0.0, 0.0
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "base_link"
        msg.twist.angular.z = float(angular_z)
        msg.twist.linear.x = float(linear_x)
        self.cmd_pub.publish(msg)

    def set_sweep(self, on):
        """Start/stop the servo sweep (only on change)."""
        if on != self.sweeping:
            self.sweeping = on
            self.sweep_pub.publish(Bool(data=on))

    def set_ready(self, ready):
        """Publish /person/ready (only on change)."""
        self.ready_since = None
        if ready != self.ready:
            self.ready = ready
            self.ready_pub.publish(Bool(data=ready))

    def update_ready(self, ok, now):
        """Ready after `ok` holds READY_ON_SECONDS; stays on until search()."""
        if self.ready or not ok:
            self.ready_since = None
            return
        if self.ready_since is None:
            self.ready_since = now
        if now - self.ready_since >= READY_ON_SECONDS:
            self.set_ready(True)

    # --- Main loop --------------------------------------------------------

    def control_loop(self):
        now = time.monotonic()

        # No odometry: stop (safety), but keep /person/ready.
        if (
            self.last_odom_time is None
            or now - self.last_odom_time > ODOM_TIMEOUT_SECONDS
        ):
            self.drive(0.0)
            self.set_sweep(False)
            return

        camera_ok = (
            self.last_position_time is not None
            and now - self.last_position_time < CAMERA_TIMEOUT_SECONDS
        )
        if self.training_status in (None, "WAITING"):
            # No session: stand still, nobody ready.
            self.drive(0.0)
            self.set_sweep(False)
            self.set_ready(False)
            return

        detected = camera_ok and self.position.person_detected
        if detected and self.person.is_confirmed(now):
            self.last_seen_time = now
            self.state = "TRACK"
            self.track(self.position, now)
        elif detected and self.person.is_possible(now):
            # Possible person: only turn to it until confirmed.
            self.drive(self.centring_speed(self.position))
            self.get_logger().info(
                "Possible person: looking closer...", throttle_duration_sec=2.0
            )
        elif self.state == "TRACK" and now - self.last_seen_time < PERSON_LOST_SECONDS:
            self.drive(0.0)  # Briefly lost: wait.
        elif self.training_status in NO_SEARCH_STATUSES:
            self.drive(0.0)  # No search during the exercise.
            self.set_sweep(False)
        else:
            self.search()

    def centring_speed(self, msg):
        """Turning speed towards the image centre."""
        error_x = msg.tracking_x - 0.5
        if abs(error_x) <= CENTRE_TOLERANCE:
            return 0.0
        return math.copysign(CENTRE_SPEED, ANGULAR_DIRECTION * error_x)

    def track(self, msg, now):
        """Centre the person, then drive to TARGET_DISTANCE_M."""
        self.set_sweep(False)

        error_x = msg.tracking_x - 0.5
        centred = abs(error_x) <= CENTRE_TOLERANCE
        angular = self.centring_speed(msg)

        lidar_fresh = (
            self.last_lidar_time is not None
            and now - self.last_lidar_time <= LIDAR_TIMEOUT_SECONDS
        )
        distance = self.lidar_distance if lidar_fresh else None  # None = unknown.

        linear = 0.0
        if distance is None:
            distance_ok = False
        else:
            error_d = distance - TARGET_DISTANCE_M  # Positive: too far.
            distance_ok = abs(error_d) <= DISTANCE_TOLERANCE_M
            shoulders_centred = (
                msg.upper_body_detected
                and abs(msg.tracking_y - 0.5) <= DRIVE_CENTRE_TOLERANCE_Y
            )
            # Only legs seen and too close: may back away.
            back_to_see_more = not msg.upper_body_detected and error_d < 0.0
            if (
                not distance_ok
                and abs(error_x) <= DRIVE_CENTRE_TOLERANCE
                and (shoulders_centred or back_to_see_more)
            ):
                linear = math.copysign(LINEAR_SPEED, error_d)

        self.drive(angular, linear)
        self.update_ready(
            msg.upper_body_detected and centred and self.servo_aligned and distance_ok,
            now,
        )

    def search(self):
        """Sweep the camera, then turn ~30°, and repeat."""
        self.set_ready(False)

        if self.state == "TRACK":  # New search from here.
            self.state = "SCAN"
            self.scan_complete = False

        if self.state == "SCAN":
            self.drive(0.0)
            self.set_sweep(True)
            if self.scan_complete:  # Sweep done: turn.
                self.target_yaw = normalize_angle(self.yaw + SEARCH_STEP)
                self.state = "ROTATE"
                self.set_sweep(False)
                self.scan_complete = False

        elif self.state == "ROTATE":
            error = normalize_angle(self.target_yaw - self.yaw)
            if abs(error) <= ROTATION_TOLERANCE:
                self.drive(0.0)
                self.state = "SCAN"
                self.scan_complete = False
            else:
                self.drive(math.copysign(ROTATION_SPEED, error))

    def destroy_node(self):
        self.drive(0.0)
        self.set_sweep(False)
        self.set_ready(False)
        time.sleep(0.2)  # Let the stop command go out.
        super().destroy_node()


def main():
    # Keep ROS alive after Ctrl+C so the stop command is sent.
    run(RobotBaseNode, ros_handles_ctrl_c=False)


if __name__ == "__main__":
    main()
