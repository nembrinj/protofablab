#!/usr/bin/env python3
"""Find the person in the camera image with MediaPipe Pose.

Outputs: /person/position
         /person/landmarks,
         /person/preview/compressed
"""

import cv2
import mediapipe as mp
import numpy as np
from mediapipe.tasks import python as mp_python
from mediapipe.tasks.python import vision
from rclpy.node import Node
from sensor_msgs.msg import CompressedImage

from adaptive_training_assistance.common import (
    IMAGE_TOPIC,
    SENSOR_QOS,
    VideoClock,
    mediapipe_model,
    run,
)
from adaptive_training_assistant_msgs.msg import PersonPosition, PoseLandmarks

MODEL = "pose_landmarker/pose_landmarker_lite/float16/latest/pose_landmarker_lite.task"
PREVIEW_TOPIC = "/person/preview/compressed"
MEDIAPIPE_CONFIDENCE = 0.6  # Detection, presence and tracking confidence.
MIN_VISIBILITY = 0.8  # A body point counts as seen only above this score.
MIN_VISIBLE_LANDMARKS = 5  # Fewer visible body points = not a person
TRACKING_FILTER_ALPHA = 0.35  # Lower = smoother, higher = more responsive.

# MediaPipe Pose indices.
NOSE, LEFT_SHOULDER, RIGHT_SHOULDER = 0, 11, 12
# Nose, shoulders, elbows, wrists, hips, knees, ankles.
TRACKING_LANDMARKS = (0, 11, 12, 13, 14, 15, 16, 23, 24, 25, 26, 27, 28)


def is_visible(point):
    return (
        point.visibility >= MIN_VISIBILITY
        and 0.0 <= point.x <= 1.0
        and 0.0 <= point.y <= 1.0
    )


def tracking_point(landmarks):
    """(detected, upper_body_detected, x, y) for one pose"""
    if not landmarks:
        return False, False, 0.0, 0.0
    # Shoulders + nose seen: always a person.
    left, right = landmarks[LEFT_SHOULDER], landmarks[RIGHT_SHOULDER]
    if is_visible(left) and is_visible(right) and is_visible(landmarks[NOSE]):
        return True, True, (left.x + right.x) / 2.0, (left.y + right.y) / 2.0
    visible = [landmarks[i] for i in TRACKING_LANDMARKS if is_visible(landmarks[i])]
    if len(visible) < MIN_VISIBLE_LANDMARKS:
        return False, False, 0.0, 0.0
    # Only part of the body: good enough to find the person, not for READY.
    return (
        True,
        False,
        sum(p.x for p in visible) / len(visible),
        sum(p.y for p in visible) / len(visible),
    )


class PersonDetectionNode(Node):
    def __init__(self):
        super().__init__("person_detection")
        options = vision.PoseLandmarkerOptions(
            base_options=mp_python.BaseOptions(
                model_asset_path=mediapipe_model(MODEL, self.get_logger())
            ),
            running_mode=vision.RunningMode.VIDEO,
            num_poses=1,
            min_pose_detection_confidence=MEDIAPIPE_CONFIDENCE,
            min_pose_presence_confidence=MEDIAPIPE_CONFIDENCE,
            min_tracking_confidence=MEDIAPIPE_CONFIDENCE,
        )
        self.detector = vision.PoseLandmarker.create_from_options(options)
        self.clock = VideoClock()
        self.smoothed = None  # Smoothed shoulder midpoint (x, y).

        self.position_pub = self.create_publisher(
            PersonPosition, "/person/position", 10
        )
        self.landmarks_pub = self.create_publisher(
            PoseLandmarks, "/person/landmarks", 10
        )
        self.preview_pub = self.create_publisher(CompressedImage, PREVIEW_TOPIC, 1)
        self.create_subscription(
            CompressedImage, IMAGE_TOPIC, self.image_callback, SENSOR_QOS
        )
        self.get_logger().info(f"Person detection started on {IMAGE_TOPIC}")

    def image_callback(self, msg):
        frame = cv2.imdecode(np.frombuffer(msg.data, dtype=np.uint8), cv2.IMREAD_COLOR)
        landmarks = None
        if frame is not None:
            image = mp.Image(
                image_format=mp.ImageFormat.SRGB,
                data=cv2.cvtColor(frame, cv2.COLOR_BGR2RGB),
            )
            try:
                result = self.detector.detect_for_video(image, self.clock.now_ms())
                landmarks = result.pose_landmarks[0] if result.pose_landmarks else None
            except Exception as exc:
                self.get_logger().warning(
                    f"Pose inference failed: {exc}", throttle_duration_sec=5.0
                )

        pose = PoseLandmarks(pose_detected=bool(landmarks))
        if landmarks:
            pose.x = [float(p.x) for p in landmarks]
            pose.y = [float(p.y) for p in landmarks]
            pose.visibility = [float(p.visibility) for p in landmarks]
        self.landmarks_pub.publish(pose)

        detected, upper_body, x, y = tracking_point(landmarks)

        # Smooth the shoulder middle; reset when lost (a new person starts fresh).
        if upper_body:
            a = TRACKING_FILTER_ALPHA
            if self.smoothed is not None:
                x, y = (
                    a * x + (1 - a) * self.smoothed[0],
                    a * y + (1 - a) * self.smoothed[1],
                )
            self.smoothed = (x, y)
        else:
            self.smoothed = None
        self.position_pub.publish(
            PersonPosition(
                person_detected=detected,
                upper_body_detected=upper_body,
                tracking_x=float(x),
                tracking_y=float(y),
            )
        )

        if frame is not None:
            self.publish_preview(
                msg.header, frame, landmarks, detected, upper_body, x, y
            )

    def publish_preview(self, header, frame, landmarks, detected, upper_body, x, y):
        """Draw the centre lines, the body points and the tracking point."""
        height, width = frame.shape[:2]
        cv2.line(frame, (width // 2, 0), (width // 2, height), (255, 255, 0), 1)
        cv2.line(frame, (0, height // 2), (width, height // 2), (255, 255, 0), 1)
        for i in TRACKING_LANDMARKS if landmarks else ():
            if is_visible(landmarks[i]):
                cv2.circle(
                    frame,
                    (int(landmarks[i].x * width), int(landmarks[i].y * height)),
                    4,
                    (0, 255, 0),
                    -1,
                )
        if detected:
            cv2.circle(frame, (int(x * width), int(y * height)), 9, (0, 0, 255), 2)
            label, color = (
                ("SHOULDER CENTER" if upper_body else "PERSON DETECTED"),
                (0, 255, 0),
            )
        else:
            label, color = "SEARCHING", (0, 165, 255)
        cv2.putText(frame, label, (15, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.6, color, 2)
        ok, encoded = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, 85])
        if ok:
            self.preview_pub.publish(
                CompressedImage(header=header, format="jpeg", data=encoded.tobytes())
            )

    def destroy_node(self):
        self.detector.close()
        super().destroy_node()


def main():
    run(PersonDetectionNode)


if __name__ == "__main__":
    main()
