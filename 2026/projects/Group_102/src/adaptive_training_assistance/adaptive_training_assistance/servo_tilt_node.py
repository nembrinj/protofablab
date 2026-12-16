#!/usr/bin/env python3
"""Tilt the camera to keep the shoulders centred; sweep it when searching.

The angle goes to the ESP32 over UDP as text, e.g. "72.50".

Inputs:  /person/position, /training/status, /training/enable,
         /servo/search_enable (from robot_base)
Outputs: UDP angle, /servo/aligned, /servo/scan_complete (to robot_base)
"""

import math
import socket
import time

from rclpy.node import Node
from std_msgs.msg import Bool, String

from adaptive_training_assistance.common import LATCHED_QOS, PersonConfirmation, run
from adaptive_training_assistant_msgs.msg import PersonPosition

SERVO_IP = "<ESP32_IP>"  # Set to the ESP32 IP (shown on its Serial Monitor).
SERVO_PORT = 4210  # ESP32 UDP port.

CONTROL_PERIOD = 0.02  # Control loop every 20 ms.
CAMERA_TIMEOUT_SECONDS = 0.75  # Same as robot_base.
PERSON_LOST_GRACE_SECONDS = 2.0  # Same as robot_base.
STABLE_TIME_SECONDS = 0.5  # Centred this long = aligned.
FROZEN_STATUSES = {"WAITING", "READY", "IN_PROGRESS", "FINISHED"}  # Servo stays still.

# Tracking (shoulders at the image centre).
TARGET_Y = 0.50  # Image centre.
DEADBAND_Y = 0.07  # Closer = centred.
ALIGNED_RELEASE_DEADBAND_Y = 0.10  # Wider once aligned: no flicker.
TRACK_SPEED = 3.0  # Tracking speed (°/s), slow.

# Angles (higher = camera points higher).
SERVO_MIN_ANGLE = 45.0  # Lowest.
SERVO_MAX_ANGLE = 130.0  # Highest.
INITIAL_SERVO_ANGLE = 70.0  # At start-up.
SEARCH_MIN_ANGLE = 70.0  # Search sweep skips the floor.
SEARCH_SPEED = 8.0  # Sweep speed (°/s).


class ServoTiltNode(Node):
    def __init__(self):
        super().__init__("servo_tilt")

        self.training_status = None
        self.position = None  # Latest /person/position.
        self.last_position_time = None
        self.last_seen_time = None  # Last time the person was visible.
        self.person = PersonConfirmation()  # Possible or confirmed person.

        self.search_enabled = False
        self.scan_complete = False
        self.scan_direction = 1.0  # 1 = up, -1 = down.
        self.angle = INITIAL_SERVO_ANGLE
        self.velocity = 0.0  # °/s.
        self.stable_since = None  # Since when centred.
        self.aligned_state = False

        self.socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.aligned_pub = self.create_publisher(Bool, "/servo/aligned", LATCHED_QOS)
        self.scan_complete_pub = self.create_publisher(
            Bool, "/servo/scan_complete", LATCHED_QOS
        )

        self.create_subscription(
            PersonPosition, "/person/position", self.position_callback, 10
        )
        self.create_subscription(
            String, "/training/status", self.status_callback, LATCHED_QOS
        )
        self.create_subscription(
            Bool, "/servo/search_enable", self.search_callback, LATCHED_QOS
        )
        self.create_subscription(
            Bool, "/training/enable", self.enable_callback, LATCHED_QOS
        )
        self.create_timer(CONTROL_PERIOD, self.control)

        self.send_angle()
        self.aligned_pub.publish(Bool(data=False))
        self.scan_complete_pub.publish(Bool(data=False))
        self.get_logger().info(f"Servo tilt started (ESP32 {SERVO_IP}:{SERVO_PORT})")

    # --- Inputs -----------------------------------------------------------

    def position_callback(self, msg):
        self.position = msg
        self.last_position_time = time.monotonic()
        if msg.person_detected:
            self.person.seen(self.last_position_time)

    def status_callback(self, msg):
        self.training_status = msg.data

    def search_callback(self, msg):
        """robot_base starts or stops an up/down sweep."""
        if msg.data and not self.search_enabled:
            self.scan_direction = 1.0
            self.not_aligned()
            self.set_scan_complete(False)
        self.search_enabled = msg.data
        self.velocity = 0.0

    def enable_callback(self, msg):
        """Start/Stop: forget the person and the alignment."""
        self.person = PersonConfirmation()
        self.last_seen_time = None
        self.velocity = 0.0
        self.not_aligned()

    def person_visible(self, now):
        """A recent position shows a person (silent camera = not visible)."""
        return (
            self.last_position_time is not None
            and now - self.last_position_time <= CAMERA_TIMEOUT_SECONDS
            and self.position.person_detected
        )

    # --- Outputs ----------------------------------------------------------

    def send_angle(self):
        """Send the servo angle to the ESP32."""
        try:
            self.socket.sendto(f"{self.angle:.2f}".encode(), (SERVO_IP, SERVO_PORT))
        except OSError as exc:
            self.get_logger().error(
                f"Could not send the angle to the ESP32: {exc}",
                throttle_duration_sec=5.0,
            )

    def set_aligned(self, value):
        """Publish /servo/aligned (only on change)."""
        if value != self.aligned_state:
            self.aligned_state = value
            self.aligned_pub.publish(Bool(data=value))

    def set_scan_complete(self, value):
        self.scan_complete = value
        self.scan_complete_pub.publish(Bool(data=value))

    def move(self, speed):
        """Set the servo speed (0 in frozen states)."""
        self.velocity = 0.0 if self.training_status in FROZEN_STATUSES else speed

    def not_aligned(self):
        self.stable_since = None
        self.set_aligned(False)

    # --- Control ----------------------------------------------------------

    def control(self):
        now = time.monotonic()
        # New angle, inside the limits.
        self.angle = max(
            SERVO_MIN_ANGLE,
            min(SERVO_MAX_ANGLE, self.angle + self.velocity * CONTROL_PERIOD),
        )
        self.send_angle()

        # A (possible) person comes before the search: centre it.
        if self.person_visible(now) and (
            self.person.is_confirmed(now) or self.person.is_possible(now)
        ):
            self.last_seen_time = now
            self.scan_complete = False
            if self.person.is_confirmed(now) and not self.position.upper_body_detected:
                # No shoulders (only legs): tilt up to find them.
                self.not_aligned()
                self.move(TRACK_SPEED)
                return
            error = self.position.tracking_y - TARGET_Y  # > 0: shoulders low.
            deadband = ALIGNED_RELEASE_DEADBAND_Y if self.aligned_state else DEADBAND_Y
            if abs(error) <= deadband:
                self.move(0.0)
                if self.stable_since is None:
                    self.stable_since = now
                self.set_aligned(now - self.stable_since >= STABLE_TIME_SECONDS)
            else:
                self.move(
                    -math.copysign(TRACK_SPEED, error)
                )  # Shoulders low: tilt down.
                self.not_aligned()
            return

        # Person not visible: hold, aligned until the grace period ends.
        if not self.search_enabled:
            self.velocity = 0.0
            if (
                self.last_seen_time is None
                or now - self.last_seen_time >= PERSON_LOST_GRACE_SECONDS
            ):
                self.not_aligned()
            return

        # Search (asked by robot_base): up to SERVO_MAX_ANGLE, down to SEARCH_MIN_ANGLE.
        self.not_aligned()
        if self.scan_complete:
            self.velocity = 0.0
            return
        if self.scan_direction > 0.0 and self.angle >= SERVO_MAX_ANGLE:
            self.scan_direction = -1.0
        elif self.scan_direction < 0.0 and self.angle <= SEARCH_MIN_ANGLE:
            self.velocity = 0.0
            self.set_scan_complete(True)
            return
        self.move(SEARCH_SPEED * self.scan_direction)

    def destroy_node(self):
        self.socket.close()
        super().destroy_node()


def main():
    run(ServoTiltNode)


if __name__ == "__main__":
    main()
