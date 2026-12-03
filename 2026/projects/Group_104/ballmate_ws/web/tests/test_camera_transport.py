"""Test subscriptions and frame throttling without ROS or a physical camera."""
import importlib.util
import os
from pathlib import Path
import sys
import types
import threading
import time
import unittest
from unittest.mock import patch


class FakeNode:
    def __init__(self, name):
        self.subscriptions = []
        self.timers = []

    def create_subscription(self, kind, topic, callback, qos):
        self.subscriptions.append(topic)
        return topic

    def create_timer(self, period, callback):
        self.timers.append(callback)

    def destroy_subscription(self, sub):
        self.subscriptions.remove(sub)

    def get_logger(self):
        return types.SimpleNamespace(info=lambda _: None, warning=lambda _: None, debug=lambda _: None)


def load_camera():
    modules = {name: types.ModuleType(name) for name in
               ('rclpy', 'rclpy.node', 'rclpy.qos', 'sensor_msgs', 'sensor_msgs.msg')}
    modules['rclpy.node'].Node = FakeNode
    modules['rclpy.qos'].qos_profile_sensor_data = types.SimpleNamespace(depth=5, reliability='BEST_EFFORT')
    modules['sensor_msgs.msg'].CompressedImage = type('CompressedImage', (), {})
    modules['sensor_msgs.msg'].Image = type('Image', (), {})
    spec = importlib.util.spec_from_file_location('camera_under_test', Path(__file__).resolve().parents[1] / 'camera.py')
    module = importlib.util.module_from_spec(spec)
    with patch.dict(sys.modules, modules):
        spec.loader.exec_module(module)
    return module


class CameraTransportTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.m = load_camera()

    def test_default_is_compressed_only(self):
        with patch.dict(os.environ, {'BALLMATE_CAMERA_DISABLED':'0','BALLMATE_CAMERA_ALLOW_RAW':'0'}):
            c = self.m.Camera()
            self.addCleanup(c.close)
        self.assertEqual(c.subscriptions, ['/image_raw/compressed'])
        self.assertEqual(c.timers, [])
        c.started -= 10
        c.check_raw_fallback()
        self.assertEqual(c.subscriptions, ['/image_raw/compressed'])

    def test_raw_requires_explicit_opt_in(self):
        with patch.dict(os.environ, {'BALLMATE_CAMERA_DISABLED':'0','BALLMATE_CAMERA_ALLOW_RAW':'1'}):
            c = self.m.Camera()
            self.addCleanup(c.close)
        c.started -= 10
        c.check_raw_fallback()
        self.assertIn('/image_raw', c.subscriptions)
        c.last_compressed = self.m.time.monotonic()
        c.check_raw_fallback()
        self.assertNotIn('/image_raw', c.subscriptions)

    def test_disabled_no_subscriptions(self):
        with patch.dict(os.environ, {'BALLMATE_CAMERA_DISABLED':'1','BALLMATE_CAMERA_ALLOW_RAW':'1'}):
            c = self.m.Camera()
            self.addCleanup(c.close)
        c.check_raw_fallback()
        self.assertEqual(c.subscriptions, [])
        self.assertEqual(c.status()['transport_mode'], 'disabled')

    def test_callback_does_not_decode_and_keeps_latest(self):
        with patch.dict(os.environ, {'BALLMATE_CAMERA_DISABLED':'1','BALLMATE_CAMERA_ALLOW_RAW':'0'}):
            c = self.m.Camera()
            self.addCleanup(c.close)
        with patch.object(self.m.cv2, 'imdecode') as decode:
            c.on_compressed(types.SimpleNamespace(data=b'123'))
            c.on_compressed(types.SimpleNamespace(data=b'4567'))
        decode.assert_not_called()
        self.assertEqual(c.pending[0].data, b'4567')
        self.assertEqual(c.dropped_frames, 1)
        self.assertEqual(c.receive_bytes[-1][1], 4)
        self.assertEqual(c.video_qos.depth, 5)
        self.assertEqual(c.video_qos.reliability, 'BEST_EFFORT')

    def test_worker_processes_newest_and_closes(self):
        with patch.dict(os.environ, {'BALLMATE_CAMERA_DISABLED':'0','BALLMATE_CAMERA_ALLOW_RAW':'0'}):
            c = self.m.Camera()
            self.addCleanup(c.close)
        entered = threading.Event()
        release = threading.Event()
        completed = threading.Event()
        processed = []
        def process(frame, source, received):
            processed.append(frame)
            if len(processed) == 1:
                entered.set()
                release.wait(2)
            else:
                completed.set()
        with patch.object(c, 'decode', side_effect=lambda msg, source: msg.data), patch.object(c, 'process', side_effect=process):
            c.on_compressed(types.SimpleNamespace(data=b'first'))
            self.assertTrue(entered.wait(1))
            c.on_compressed(types.SimpleNamespace(data=b'old'))
            c.on_compressed(types.SimpleNamespace(data=b'newest'))
            release.set()
            self.assertTrue(completed.wait(1))
            c.close()
        self.assertEqual(processed, [b'first', b'newest'])
        self.assertFalse(c.worker.is_alive())

    def test_real_jpeg_detection_through_worker(self):
        import numpy as np
        with patch.dict(os.environ, {'BALLMATE_CAMERA_DISABLED':'0','BALLMATE_CAMERA_ALLOW_RAW':'0'}):
            c = self.m.Camera()
            self.addCleanup(c.close)
        frame = np.zeros((480, 640, 3), dtype=np.uint8)
        self.m.cv2.circle(frame, (320, 240), 30, (0, 100, 255), -1)
        jpeg = self.m.cv2.imencode('.jpg', frame)[1].tobytes()
        c.on_compressed(types.SimpleNamespace(data=jpeg))
        deadline = time.monotonic() + 2
        while c.frame_seq < 1 and time.monotonic() < deadline:
            time.sleep(.01)
        status = c.status()
        self.assertTrue(status['connected'])
        self.assertEqual(status['frame_seq'], 1)
        self.assertIsNotNone(status['ball'])
        self.assertIsNotNone(c.frame())

    def test_stale_capture_rejected(self):
        with patch.dict(os.environ, {'BALLMATE_CAMERA_DISABLED':'0','BALLMATE_CAMERA_ALLOW_RAW':'0'}):
            c = self.m.Camera()
            self.addCleanup(c.close)
        stamp = types.SimpleNamespace(sec=int(time.time()) - 5, nanosec=0)
        c.on_compressed(types.SimpleNamespace(data=b'old', header=types.SimpleNamespace(stamp=stamp)))
        deadline = time.monotonic() + 1
        while not c.stale_frames and time.monotonic() < deadline:
            time.sleep(.005)
        self.assertEqual(c.stale_frames, 1)
        self.assertFalse(c.status()['connected'])

    def test_worker_processes_without_artificial_delay(self):
        with patch.dict(os.environ, {'BALLMATE_CAMERA_DISABLED':'0','BALLMATE_CAMERA_ALLOW_RAW':'0'}):
            c = self.m.Camera()
            self.addCleanup(c.close)
        processed = threading.Event()
        times = []
        def process(frame, source, received):
            times.append(time.monotonic())
            processed.set()
        with patch.object(c, 'decode', side_effect=lambda msg, source: msg.data), patch.object(c, 'process', side_effect=process):
            for i in range(8):
                processed.clear()
                c.on_compressed(types.SimpleNamespace(data=b'frame'))
                self.assertTrue(processed.wait(1))
        self.assertEqual(len(times), 8)
        self.assertLess(times[-1] - times[0], .40)
