"""Acquisition timestamps, reordered frames, and model ownership without ROS/ML."""

from gait_monitor.pipeline import PosePipeline
import numpy as np
import pytest


def decode(data):
    return np.zeros((480, 640, 3), np.uint8)


class Detector:
    def __init__(self):
        self.timestamps = []
        self.closed = False

    def detect(self, frame, timestamp):
        self.timestamps.append(timestamp)
        return []

    def close(self):
        self.closed = True


def test_model_receives_relative_time_while_measurement_preserves_source_time():
    detector = Detector()
    pipeline = PosePipeline(lambda: detector, decode)
    first, _, header = pipeline((100_000_000_000, 'optical header', b'image'))
    second, _, _ = pipeline((100_100_000_000, 'optical header', b'image'))
    assert (first.stamp_s, second.stamp_s) == pytest.approx((100, 100.1))
    assert detector.timestamps == [0, 100]
    assert header == 'optical header'
    assert pipeline((100_100_000_000, None, b'image')) is None
    assert pipeline((100_050_000_000, None, b'image')) is None
    assert detector.timestamps == [0, 100]
    pipeline.close()
    assert detector.closed


def test_bag_loop_recreates_model_and_resets_count_epoch():
    detectors = []

    def factory():
        detector = Detector()
        detectors.append(detector)
        return detector

    pipeline = PosePipeline(factory, decode)
    first, _, _ = pipeline((10_000_000_000, None, b'image'))
    second, _, _ = pipeline((0, None, b'image'))
    assert first.run_id != second.run_id
    assert detectors[0].closed
    assert detectors[1].timestamps == [0]
    pipeline.close()
