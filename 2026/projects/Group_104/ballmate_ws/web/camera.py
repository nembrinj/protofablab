"""ROS camera: read video, recognize objects, and provide JPEG for the website."""

import json
import os
import time
from collections import deque
from pathlib import Path
from threading import Condition, RLock, Thread

import cv2
import numpy as np
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage, Image

from rehab_monitor import RehabMonitor

from vision_detection import (BALL_DIAMETER_CM, MARKER_SIZE_CM, DEFAULT_HSV,
                              detect_ball, detect_markers, estimate_distance_cm,
                              marker_pose, detect_sock_patches, fit_ball_hsv,
                              find_ball_circle, find_ball_candidate)

CALIBRATION_FILE = Path(__file__).with_name('camera_calibration.json')
VISION_FILE = Path(__file__).with_name('vision_settings.json')
MAX_CAPTURE_AGE = 1.5  # Seconds; never navigate using stale images.
MAX_FUTURE_STAMP = 0.25


class Camera(Node):
    def __init__(self):
        super().__init__('ballmate_camera')
        self.lock = RLock()
        self.started = time.monotonic()
        self.last_frame = 0.0
        self.frame_seq = 0
        self.last_compressed = 0.0
        self.pending = None
        self.condition = Condition()
        self.worker = None
        self.closing = False
        self.dropped_frames = 0
        self.stale_frames = 0
        self.last_capture_age = None
        self.processing_ms = 0.0
        self.frame_times = deque(maxlen=30)
        self.receive_times = deque(maxlen=120)
        self.receive_bytes = deque(maxlen=120)
        self.raw_allowed = os.environ.get('BALLMATE_CAMERA_ALLOW_RAW') == '1'
        self.disabled = os.environ.get('BALLMATE_CAMERA_DISABLED') == '1'
        self.raw_sub = None
        self.jpeg = None
        placeholder = np.zeros((360, 640, 3), dtype=np.uint8)
        cv2.putText(placeholder, 'Waiting for camera...', (110, 180),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.8, (230, 230, 230), 2)
        self.offline_jpeg = cv2.imencode('.jpg', placeholder)[1].tobytes()
        self.ball = None
        self.ball_candidate = None
        self.marker = None
        self.markers = []
        self.marker_history = deque(maxlen=6)
        self.monitor = RehabMonitor(Path(__file__).with_name('logs'))
        self.width = 640
        self.streak = 0
        self.ball_samples = deque(maxlen=6)
        self.tracked_ball = None
        self.tracked_time = 0.0
        self.auto_adjust = False
        self.last_auto_calibration = 0.0
        self.latest_frame = None
        self.source = 'Waiting'
        self.aruco_supported = hasattr(cv2, 'aruco')
        self.focal_px = None
        self.hsv_range = DEFAULT_HSV
        self.show_mask = False
        if VISION_FILE.exists():
            try:
                values = json.loads(VISION_FILE.read_text())
                self.hsv_range = self.valid_hsv(values)
                self.auto_adjust = bool(values.get("auto_adjust", False))
            except (OSError, ValueError, TypeError, KeyError):
                pass
        if CALIBRATION_FILE.exists():
            try:
                value = float(json.loads(CALIBRATION_FILE.read_text())['focal_px'])
                if 100 < value < 5000:
                    self.focal_px = value
            except (ValueError, KeyError, OSError, TypeError):
                pass

        # Standard sensor QoS (depth 5). The worker still keeps one pending frame.
        self.video_qos = qos_profile_sensor_data
        if self.disabled:
            self.source = 'Disabled for diagnostics'
            self.get_logger().info('Camera subscriptions disabled for network diagnostic')
        else:
            # Limit OpenCV's internal thread pool, leaving CPU for ROS and SLAM.
            cv2.setNumThreads(1)
            self.worker = Thread(target=self.work, name='camera-worker', daemon=True)
            self.worker.start()
            self.create_subscription(CompressedImage, '/image_raw/compressed',
                                     self.on_compressed, self.video_qos)
            # Never silently subscribe to full-size raw images on a weak Wi-Fi link.
            if self.raw_allowed:
                self.create_timer(1.0, self.check_raw_fallback)
            else:
                self.source = 'Waiting for JPEG'
                self.get_logger().info('Compressed-only camera; raw fallback disabled')

    def check_raw_fallback(self):
        if self.disabled or not self.raw_allowed:
            return
        compressed_ok = time.monotonic() - self.last_compressed < 2.0
        if compressed_ok and self.raw_sub is not None:
            self.destroy_subscription(self.raw_sub)
            self.raw_sub = None
        elif not compressed_ok and self.raw_sub is None:
            if time.monotonic() - self.started > 3.0:
                self.raw_sub = self.create_subscription(
                    Image, '/image_raw', self.on_raw, self.video_qos)

    def on_compressed(self, msg):
        received = time.monotonic()
        self.last_compressed = received
        self.submit(msg, 'JPEG', received)

    def on_raw(self, msg):
        received = time.monotonic()
        if received - self.last_compressed >= 2.0:
            self.submit(msg, 'Raw', received)

    def submit(self, msg, source, received):
        # The callback does not decode or run any computer vision.
        with self.lock:
            self.receive_times.append(received)
            self.receive_bytes.append((received, len(msg.data)))
        with self.condition:
            if self.closing:
                return
            if self.pending is not None:
                self.dropped_frames += 1
            self.pending = (msg, source, received)
            self.condition.notify()

    def work(self):
        while True:
            with self.condition:
                self.condition.wait_for(lambda: self.closing or self.pending is not None)
                if self.closing:
                    return
                msg, source, received = self.pending
                self.pending = None
            started = time.monotonic()
            stamp = getattr(getattr(msg, 'header', None), 'stamp', None)
            capture_age = (time.time() - stamp.sec - stamp.nanosec * 1e-9
                           if stamp and (stamp.sec or stamp.nanosec) else None)
            # Reject stale queued frames and invalid capture timestamps.
            if (started - received > 0.5 or
                    (capture_age is not None and
                     not -MAX_FUTURE_STAMP <= capture_age < MAX_CAPTURE_AGE)):
                with self.lock:
                    self.stale_frames += 1
                    self.last_capture_age = capture_age
                continue
            # Use capture age for control freshness; never make old frames fresh.
            observed = min(received, started - max(0.0, capture_age or 0.0))
            try:
                frame = self.decode(msg, source)
                if frame is not None:
                    self.process(frame, source, observed)
                    with self.lock:
                        self.processing_ms = (time.monotonic() - started) * 1000
                        self.last_capture_age = (capture_age + time.monotonic() - started
                                                 if capture_age is not None else None)
            except Exception as exc:
                self.get_logger().warning(f'Camera frame skipped: {exc}')

    @staticmethod
    def decode(msg, source):
        if source == 'JPEG':
            return cv2.imdecode(np.frombuffer(msg.data, dtype=np.uint8), cv2.IMREAD_COLOR)
        if msg.encoding not in ('rgb8', 'bgr8') or msg.step < msg.width * 3:
            return None
        pixels = np.frombuffer(msg.data, dtype=np.uint8)
        if pixels.size != msg.height * msg.step:
            return None
        frame = pixels.reshape(msg.height, msg.step)[:, :msg.width * 3]
        frame = frame.reshape(msg.height, msg.width, 3).copy()
        return cv2.cvtColor(frame, cv2.COLOR_RGB2BGR) if msg.encoding == 'rgb8' else frame

    def close(self):
        with self.condition:
            self.closing = True
            self.pending = None
            self.condition.notify_all()
        if self.worker is not None:
            self.worker.join(timeout=2)

    @staticmethod
    def valid_hsv(values):
        keys = ('h_min', 'h_max', 's_min', 'v_min')
        h_min, h_max, s_min, v_min = (int(values[key]) for key in keys)
        if not (0 <= h_min < h_max <= 179 and 0 <= s_min <= 255 and 0 <= v_min <= 255):
            raise ValueError('Invalid HSV range')
        return h_min, h_max, s_min, v_min

    def update_hsv(self, values):
        hsv_range = self.valid_hsv(values)
        with self.lock:
            self.hsv_range = hsv_range
            self.ball_samples.clear()
            self.tracked_ball = None
            self.ball = None
            self.save_color_settings()
        return 'Orange color range saved'

    def save_color_settings(self):
        settings = dict(zip(('h_min', 'h_max', 's_min', 'v_min'), self.hsv_range))
        settings['auto_adjust'] = self.auto_adjust
        VISION_FILE.write_text(json.dumps(settings, indent=2))

    def set_auto_adjust(self, enabled):
        with self.lock:
            self.auto_adjust = bool(enabled)
            self.save_color_settings()
        return 'Automatic color adjustment ' + ('enabled' if enabled else 'disabled')

    def calibrate_color(self, x=None, y=None):
        """Fit color thresholds around the visible/selected ball; avoid the floor."""
        with self.lock:
            if time.monotonic() - self.last_frame > 1.5 or self.latest_frame is None:
                raise ValueError('Camera is offline')
            frame = self.latest_frame.copy()
            ball = self.ball or (self.tracked_ball if time.monotonic() - self.tracked_time < 0.6 else None)
            current = self.hsv_range
        if x is None or y is None:
            if not ball:
                raise ValueError('Click the center of the ball in the video first')
            center, radius = (ball['x'], ball['y']), ball['radius']
        else:
            if not (0 <= x < frame.shape[1] and 0 <= y < frame.shape[0]):
                raise ValueError('Selected point is outside the image')
            center, radius = find_ball_circle(frame, x, y, ball)
        fitted = fit_ball_hsv(frame, center, radius, current)
        with self.lock:
            self.hsv_range = fitted
            self.auto_adjust = True
            self.last_auto_calibration = time.monotonic()
            self.ball_samples.clear()
            self.save_color_settings()
        return f'Color calibrated: H {fitted[0]}–{fitted[1]}, S {fitted[2]}+, V {fitted[3]}+; auto-adjust ON'

    def set_mask_preview(self, enabled):
        with self.lock:
            self.show_mask = bool(enabled)
        return 'Color mask ' + ('enabled' if enabled else 'disabled')

    def process(self, frame, source, received):
        # Single worker; use capture/receive time for freshness, not completion time.
        now = received
        with self.lock:
            hsv_range = self.hsv_range
            show_mask = self.show_mask
        ball, mask = detect_ball(frame, hsv_range)
        candidate = find_ball_candidate(mask) if ball is None else None
        markers, aruco_ok = detect_markers(frame)
        width, height = frame.shape[1], frame.shape[0]
        for marker_item in markers:
            marker_item['pose'] = marker_pose(marker_item, self.focal_px, width, height)
        marker = next((m for m in markers if m['id'] == 0),
                      markers[0] if markers else None)
        # Only analyze socks during explicit recording (avoid extra CPU work).
        monitor_running = self.monitor.status()['recording']
        socks = detect_sock_patches(frame) if monitor_running else []
        if monitor_running:
            self.monitor.update(socks, width, height)

        preview = cv2.cvtColor(mask, cv2.COLOR_GRAY2BGR) if show_mask else frame.copy()
        focal = self.focal_px
        if candidate:
            cv2.circle(preview, (candidate['x'], candidate['y']), 10, (0, 180, 255), 2)
            cv2.putText(preview, 'Possible ball', (max(5, candidate['x'] - 50),
                        max(25, candidate['y'] - 20)), cv2.FONT_HERSHEY_SIMPLEX,
                        0.45, (0, 180, 255), 1)
        if ball:
            center = (ball['x'], ball['y'])
            cv2.circle(preview, center, round(ball['radius']), (0, 255, 0), 2)
            distance = estimate_distance_cm(focal, BALL_DIAMETER_CM,
                                            ball['diameter_px'])
            caption = 'Ball' + (f' {distance} cm' if distance else '')
            cv2.putText(preview, caption, (max(5, center[0] - 40), max(25, center[1] - 25)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
        for m in markers:
            corners = np.array(m['corners'], dtype=np.int32)
            cv2.polylines(preview, [corners], True, (255, 220, 0), 2)
            distance = estimate_distance_cm(focal, MARKER_SIZE_CM, m['size_px'])
            caption = f'ArUco {m["id"]}' + (f' {distance} cm' if distance else '')
            cv2.putText(preview, caption, (m['x'], max(20, m['y'] - 25)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 220, 0), 2)

        for point in socks:
            cv2.circle(preview, (point['x'], point['y']), 8, (255, 255, 0), 2)
            cv2.putText(preview, 'Sock', (point['x'] + 10, point['y']),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 0), 2)

        ok, jpeg = cv2.imencode('.jpg', preview, [cv2.IMWRITE_JPEG_QUALITY, 70])
        if not ok:
            return
        with self.lock:
            self.streak = self.streak + 1 if ball else 0
            if ball:
                if self.tracked_ball and (abs(ball['x'] - self.tracked_ball['x']) >
                        max(45, 2.5 * self.tracked_ball['radius']) or
                        not .45 < ball['radius'] / max(self.tracked_ball['radius'], 1) < 2.2):
                    self.ball_samples.clear()
                self.tracked_ball = dict(ball)
                self.tracked_time = now
            self.ball_samples.append(bool(ball))
            self.ball = ball
            self.ball_candidate = candidate
            self.latest_frame = frame.copy()
            self.marker = marker
            self.markers = markers
            current_ids = {m['id'] for m in markers}
            self.marker_history.append(current_ids)
            self.aruco_supported = aruco_ok
            self.width = frame.shape[1]
            self.jpeg = jpeg.tobytes()
            self.last_frame = now
            self.frame_seq += 1
            self.frame_times.append(time.monotonic())
            self.source = source
            # Never learn from an old position: the ball MUST be visible now.
            # Four recent matches guard against changing thresholds on noise.
            adapt = (self.auto_adjust and ball is not None and
                     sum(self.ball_samples) >= 4 and
                     now - self.tracked_time < 0.2 and
                     now - self.last_auto_calibration >= 12.0)
            tracked = dict(ball) if adapt else None
            if adapt:
                self.last_auto_calibration = now
        if tracked:
            try:
                fitted = fit_ball_hsv(frame, (tracked['x'], tracked['y']),
                                      tracked['radius'], hsv_range, gentle=True)
                with self.lock:
                    if self.auto_adjust and self.hsv_range == hsv_range and fitted != hsv_range:
                        self.hsv_range = fitted
                        self.save_color_settings()
            except (ValueError, OSError) as exc:
                self.get_logger().debug(f'Color refinement skipped: {exc}')

    def status(self):
        with self.lock:
            online = time.monotonic() - self.last_frame < 1.5
            ball = dict(self.ball) if online and self.ball else None
            marker = dict(self.marker) if online and self.marker else None
            markers = []
            if online:
                for m in self.markers:
                    item = dict(m)
                    item.pop('corners', None)
                    item['distance_cm'] = estimate_distance_cm(
                        self.focal_px, MARKER_SIZE_CM, m['size_px'])
                    markers.append(item)
            if ball:
                ball['distance_cm'] = estimate_distance_cm(
                    self.focal_px, BALL_DIAMETER_CM, ball['diameter_px'])
            if marker:
                marker.pop('corners', None)
                marker['distance_cm'] = estimate_distance_cm(
                    self.focal_px, MARKER_SIZE_CM, marker['size_px'])
            age = time.monotonic() - self.tracked_time
            stable = online and sum(self.ball_samples) >= 2 and age < .65
            tracked_ball = dict(self.tracked_ball) if stable and self.tracked_ball else None
            if tracked_ball:
                tracked_ball['distance_cm'] = estimate_distance_cm(
                    self.focal_px, BALL_DIAMETER_CM, tracked_ball['diameter_px'])
            fps = 0.0
            if online and len(self.frame_times) >= 2:
                elapsed = self.frame_times[-1] - self.frame_times[0]
                if elapsed > 0:
                    fps = (len(self.frame_times) - 1) / elapsed
            received_fps = 0.0
            recent = [t for t in self.receive_times if time.monotonic() - t < 4.0]
            if len(recent) >= 2 and recent[-1] > recent[0]:
                received_fps = (len(recent) - 1) / (recent[-1] - recent[0])
            payload_mbps = sum(n for t, n in self.receive_bytes
                               if time.monotonic() - t < 4.0) * 8 / 4e6
            mode = 'disabled' if self.disabled else ('JPEG + raw opt-in' if self.raw_allowed else 'JPEG only')
            return {'connected': online, 'source': self.source if online else 'Offline',
                    'transport_mode': mode, 'payload_mbps': round(payload_mbps, 2),
                    'max_process_fps': None,  # Source-paced worker, no artificial limit.
                    'stale_frames': self.stale_frames,
                    'processing_ms': round(self.processing_ms, 1),
                    'capture_age_s': round(self.last_capture_age, 3) if self.last_capture_age is not None else None,
                    'dropped_frames': self.dropped_frames,
                    'fps': round(fps, 1), 'received_fps': round(received_fps, 1),
                    'frame_age_s': round(time.monotonic() - self.last_frame, 2), 'frame_seq': self.frame_seq,
                    'ball': ball, 'ball_candidate': self.ball_candidate if online else None,
                    'marker': marker, 'markers': markers,
                    'stable_marker_ids': [i for i in set().union(*self.marker_history)
                                          if sum(i in frame_ids for frame_ids in self.marker_history) >= 2]
                                         if online and self.marker_history else [],
                    'rehab': self.monitor.status(),
                    'calibrated': self.focal_px is not None,
                    'aruco': self.aruco_supported, 'width': self.width, 'focal_px': self.focal_px,
                    'stable_ball': stable, 'tracked_ball': tracked_ball,
                    'ball_age': round(age, 2) if age < 999 else None,
                    'auto_adjust': self.auto_adjust,
                    'hsv': dict(zip(('h_min', 'h_max', 's_min', 'v_min'), self.hsv_range)),
                    'mask_preview': self.show_mask}

    def frame(self):
        with self.lock:
            return self.jpeg if time.monotonic() - self.last_frame < 1.5 else self.offline_jpeg

    def start_observation(self):
        if time.monotonic() - self.last_frame >= 1.5:
            raise ValueError('Camera is offline')
        return self.monitor.start()

    def stop_observation(self):
        return self.monitor.stop()

    def calibrate(self, target):
        with self.lock:
            if time.monotonic() - self.last_frame >= 1.5:
                raise ValueError('Camera is offline')
            if target == 'ball' and self.ball:
                object_cm, pixels = BALL_DIAMETER_CM, self.ball['diameter_px']
            elif target == 'marker' and self.marker:
                object_cm, pixels = MARKER_SIZE_CM, self.marker['size_px']
            else:
                raise ValueError(f'Cannot see {target} for calibration')
            # Reference object must be exactly 40 cm from the CAMERA LENS.
            focal = pixels * 40.0 / object_cm
            if not 100 < focal < 5000:
                raise ValueError('Object size is unreliable; reposition it')
            self.focal_px = round(focal, 2)
            CALIBRATION_FILE.write_text(json.dumps({'focal_px': self.focal_px}, indent=2))
            return f'Camera calibrated with {target} at 40 cm'
