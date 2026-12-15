"""Thumbs up (start) / thumbs down (stop), held for HOLD_SECONDS.

Published once on /gesture; ignored while the arms are raised. Runs only
in READY and IN_PROGRESS (saves CPU); training_logic decides what it does.
"""

import time

import cv2
import mediapipe as mp
import numpy as np
from mediapipe.tasks import python as mp_python
from mediapipe.tasks.python import vision
from rclpy.node import Node
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import String

from adaptive_training_assistance.common import (
    IMAGE_TOPIC,
    LATCHED_QOS,
    SENSOR_QOS,
    VideoClock,
    mediapipe_model,
    run,
)

ACTIVE_STATES = {"READY", "IN_PROGRESS"}  # When gestures are used.
HOLD_SECONDS = 2.0  # Hold this long to send.
MISS_TOLERANCE_SECONDS = 0.6  # Shorter gaps keep the hold.
MIN_SCORE = 0.5  # Minimum confidence.

GESTURES = {"Thumb_Up": "start", "Thumb_Down": "stop"}
MODEL = "gesture_recognizer/gesture_recognizer/float16/latest/gesture_recognizer.task"


def pick_gesture(hands):
    """The most confident start/stop gesture over all hands, or None."""
    best, best_score = None, MIN_SCORE
    for categories in hands:
        for name, score in categories:
            if name in GESTURES and score >= best_score:
                best, best_score = GESTURES[name], score
    return best


class GestureNode(Node):
    def __init__(self):
        super().__init__("gesture")

        options = vision.GestureRecognizerOptions(
            base_options=mp_python.BaseOptions(
                model_asset_path=mediapipe_model(MODEL, self.get_logger())
            ),
            running_mode=vision.RunningMode.VIDEO,
            num_hands=2,
        )
        self.recognizer = vision.GestureRecognizer.create_from_options(options)

        self.training_status = None
        self.arms_raised = False  # Arms up: ignore gestures.
        self.clock = VideoClock()
        self.reset_hold()

        self.gesture_pub = self.create_publisher(String, "/gesture", 10)
        self.create_subscription(
            CompressedImage, IMAGE_TOPIC, self.image_callback, SENSOR_QOS
        )
        self.create_subscription(
            String, "/training/status", self.status_callback, LATCHED_QOS
        )
        self.create_subscription(
            String, "/exercise/feedback", self.exercise_callback, 10
        )
        self.get_logger().info(
            f"Gestures: thumbs up = start, thumbs down = stop (hold {HOLD_SECONDS:.1f}s)"
        )

    def reset_hold(self):
        self.current = None  # Gesture being held.
        self.since = None  # When the hold started.
        self.last_seen = None  # When `current` was last recognised.
        self.fired = False  # Already published for this hold.

    def status_callback(self, msg):
        self.training_status = msg.data
        if msg.data not in ACTIVE_STATES:
            self.reset_hold()

    def exercise_callback(self, msg):
        self.arms_raised = msg.data == "Arms raised"
        if self.arms_raised:
            self.reset_hold()

    def image_callback(self, msg):
        if self.training_status not in ACTIVE_STATES or self.arms_raised:
            return

        frame = cv2.imdecode(np.frombuffer(msg.data, dtype=np.uint8), cv2.IMREAD_COLOR)
        if frame is None:
            return
        image = mp.Image(
            image_format=mp.ImageFormat.SRGB,
            data=cv2.cvtColor(frame, cv2.COLOR_BGR2RGB),
        )
        try:
            result = self.recognizer.recognize_for_video(image, self.clock.now_ms())
        except Exception as exc:
            self.get_logger().warning(
                f"Gesture recognition failed: {exc}", throttle_duration_sec=5.0
            )
            return

        hands = [[(c.category_name, c.score) for c in hand] for hand in result.gestures]
        self.update(pick_gesture(hands), time.monotonic())

    def update(self, gesture, now):
        if gesture is None:
            # Brief misses are tolerated; a longer gap ends the hold, so the
            # gesture must be released before it can fire again.
            if (
                self.current is not None
                and now - self.last_seen > MISS_TOLERANCE_SECONDS
            ):
                self.current, self.since, self.fired = None, None, False
            return
        if gesture != self.current:
            self.current, self.since, self.fired = gesture, now, False
        self.last_seen = now
        if not self.fired and now - self.since >= HOLD_SECONDS:
            self.fired = True
            self.gesture_pub.publish(String(data=gesture))
            self.get_logger().info(f"Gesture: {gesture}")

    def destroy_node(self):
        self.recognizer.close()
        super().destroy_node()


def main():
    run(GestureNode)


if __name__ == "__main__":
    main()
