"""A recording's video gives two videos and two tables, with one row per frame."""

import csv
import shutil
from types import SimpleNamespace

import cv2
import numpy as np
import pytest

from walk_analysis import video_steps

pytestmark = pytest.mark.skipif(shutil.which('ffmpeg') is None, reason='needs ffmpeg')


class Detector:
    """Stands in for the pose model: the ankles open wide and close again, twice."""

    def __init__(self, name, model_dir):
        self.spreads = iter([0, 0, 0.1, 0.2, 0.1, 0, 0, 0.1, 0.2, 0.1, 0])

    def detect(self, frame, timestamp_ms):
        spread = next(self.spreads)
        points = [SimpleNamespace(x=0.0, y=0.0, visibility=0.0) for _ in range(33)]
        for side, x in enumerate((0.5 - spread / 2, 0.5 + spread / 2)):
            for joint, joint_x, y in ((23, 0.5, 0.3), (25, (0.5 + x) / 2, 0.55), (27, x, 0.8)):
                points[joint + side] = SimpleNamespace(x=joint_x, y=y, visibility=0.9)
        return points

    def close(self):
        pass


@pytest.mark.parametrize('algorithm, steps', [('ankle_spread', 2), ('foot_motion', 0)])
def test_every_frame_and_step_is_written(tmp_path, monkeypatch, algorithm, steps):
    source = tmp_path / 'walk.avi'
    writer = cv2.VideoWriter(str(source), cv2.VideoWriter_fourcc(*'MJPG'), 5, (320, 240))
    for _ in range(11):
        writer.write(np.full((240, 320, 3), 90, np.uint8))  # the picture itself never moves
    writer.release()
    monkeypatch.setattr(video_steps, 'PoseDetector', Detector)
    result = video_steps.analyze_video(source, output_dir=tmp_path / 'out', algorithm=algorithm)
    assert (result['total_frames'], result['total_steps']) == (11, steps)
    for key, rows in (('frames_csv', 11), ('steps_csv', steps)):
        with result[key].open() as table:
            assert len(list(csv.DictReader(table))) == rows
    for key in ('video', 'skeleton_video'):
        assert cv2.VideoCapture(str(result[key])).get(cv2.CAP_PROP_FRAME_COUNT) == 11


def test_a_missing_video_is_an_error(tmp_path):
    with pytest.raises(FileNotFoundError):
        video_steps.analyze_video(tmp_path / 'none.mp4', output_dir=tmp_path)
