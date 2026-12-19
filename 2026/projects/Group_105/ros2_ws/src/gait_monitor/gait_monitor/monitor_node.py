"""ROS 2 node: compressed camera frames in, the walker's steps and gait out."""

from dataclasses import fields
from pathlib import Path
import time

import cv2
from gait_interfaces.msg import GaitState, StepEvent
from gait_monitor.pipeline import PosePipeline
from gait_monitor.step_rules import STEP_RULES
from gait_monitor.worker import LatestFrameWorker
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import String
from walk_analysis.pose_models import MODEL_SPECS, PoseDetector


class MonitorNode(Node):
    """Keep callbacks responsive while a single worker owns inference."""

    def __init__(self):
        super().__init__('gait_monitor')
        algorithm = self.declare_parameter('algorithm', 'foot_motion').value
        if algorithm not in STEP_RULES:
            raise ValueError(f'unknown algorithm {algorithm!r}; choose from {list(STEP_RULES)}')
        rule, settings = STEP_RULES[algorithm]
        config = settings(**{
            field.name: self.declare_parameter(f'{algorithm}.{field.name}', field.default).value
            for field in fields(settings)
        })
        model = self.declare_parameter('model', 'yolo11n').value
        model_dir = Path(self.declare_parameter('model_dir', '').value).expanduser()
        if model not in MODEL_SPECS:
            raise ValueError(f'unknown model {model!r}; choose from {list(MODEL_SPECS)}')
        if not (model_dir / MODEL_SPECS[model]['file']).is_file():
            raise ValueError(
                f'no {MODEL_SPECS[model]["file"]} in model_dir ({model_dir}): set model_dir, '
                f'or download it: python -m walk_analysis download-model --model {model}')
        self._model = model
        self._timeout = self.declare_parameter('camera_timeout_s', 2.0).value
        if not np.isfinite(self._timeout) or self._timeout <= 0:
            raise ValueError('camera_timeout_s must be positive')
        image_topic = self.declare_parameter(
            'image_topic', '/camera/image_raw/compressed').value
        self._states = self.create_publisher(GaitState, '/gait/state', 10)
        self._events = self.create_publisher(StepEvent, '/gait/steps', 100)
        self._health = self.create_publisher(String, '/gait/health', 10)
        self._status = 'waiting'
        self._last_result = time.monotonic()
        self._last_frame = time.monotonic()
        self._pipeline = PosePipeline(
            lambda: PoseDetector(model, model_dir),
            lambda data: cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_COLOR),
            rule(config),
        )
        self._worker = LatestFrameWorker(self._pipeline, self._pipeline.close)
        self.create_subscription(
            CompressedImage, image_topic, self._on_frame, qos_profile_sensor_data)
        self.create_timer(0.02, self._publish_results)
        self.create_timer(0.5, self._check_health)
        self.get_logger().info(
            f'Camera {image_topic}, model {model}, algorithm {self._pipeline.rule.algorithm}')

    def _on_frame(self, frame):
        if not 0 < len(frame.data) <= 5_000_000:
            self.get_logger().warn(
                'Compressed image is empty or too large', throttle_duration_sec=5.0)
            return
        self._last_frame = time.monotonic()
        stamp = frame.header.stamp
        stamp_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
        age_s = (self.get_clock().now().nanoseconds - stamp_ns) * 1e-9
        if abs(age_s) > self._timeout:
            self._status = 'stale_timestamp'
            self.get_logger().warn(
                'Stale camera timestamp; synchronize clocks or replay with use_sim_time',
                throttle_duration_sec=5)
            return
        self._worker.submit((stamp_ns, frame.header, bytes(frame.data)))

    def _publish_results(self):
        for result, error in self._worker.drain():
            if error is not None:
                self._status = 'error'
                self.get_logger().error(str(error), throttle_duration_sec=5)
                continue
            if result is None:
                continue
            gait, events, header = result
            age_s = self.get_clock().now().nanoseconds * 1e-9 - gait.stamp_s
            if abs(age_s) > self._timeout:
                self._status = 'stale_timestamp'
                continue  # inference may have finished after a clock jump or long stall
            self._last_result = time.monotonic()
            self._status = 'ok' if gait.legs_visible else (
                'legs_unavailable' if gait.pose_detected else 'no_pose')
            for step in events:
                self._events.publish(self._step_message(step, header))
            self._states.publish(self._state_message(gait, header))

    def _step_message(self, step, header):
        event = StepEvent(
            run_id=step.run_id, event_id=step.event_id, foot=step.foot,
            prominence=step.prominence, algorithm=self._pipeline.rule.algorithm)
        event.header.frame_id = header.frame_id
        # The time of the step, in a frame before this one.
        event.header.stamp.sec, event.header.stamp.nanosec = divmod(
            round(step.stamp_s * 1e9), 1_000_000_000)
        return event

    def _state_message(self, gait, header):
        return GaitState(
            header=header, run_id=gait.run_id, model=self._model,
            algorithm=self._pipeline.rule.algorithm,
            pose_detected=gait.pose_detected, legs_visible=gait.legs_visible,
            steps=gait.steps, cadence_spm=gait.cadence_spm,
            time_since_last_step_s=gait.time_since_last_step_s)

    def _check_health(self):
        if time.monotonic() - min(self._last_frame, self._last_result) > self._timeout:
            self._status = 'camera_timeout'
        self._health.publish(String(data=self._status))

    def destroy_node(self):
        if not self._worker.stop():
            self.get_logger().warn('Inference has not returned; terminating worker with process')
        super().destroy_node()


def main(args=None):
    """Run the camera measurement node."""
    rclpy.init(args=args)
    node = None
    try:
        node = MonitorNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
