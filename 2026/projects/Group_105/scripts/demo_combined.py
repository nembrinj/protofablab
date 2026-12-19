"""Synthetic single-computer integration demo: camera + LiDAR → walk → MQTT JSON.

No ROS, camera, model downloads, or broker required. This checks wiring and units,
not real-world sensor accuracy. The real runtime uses the same measurement code.
The camera's steps are counted with the older rule (ankle_spread): foot_motion, the
default with the robot, needs real pictures.
"""

import math
from pathlib import Path
import sys
from types import SimpleNamespace

root = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(root / 'walk_analysis_with_camera' / 'src')] + [
    str(root / 'ros2_ws' / 'src' / name) for name in ('walk_session', 'session_reporter')]

from session_reporter.reporter import walk_payload  # noqa: E402
from walk_analysis.streaming import StreamingGait  # noqa: E402
from walk_session.camera import CameraFrame, CameraHistory, CameraStep  # noqa: E402
from walk_session.session import Seen, WalkSession  # noqa: E402


def run_demo():
    """Exercise the real aggregation/reporting path with synchronized fake sensors."""
    stream, session, camera = StreamingGait(), WalkSession(), CameraHistory()
    for index in range(181):
        stamp = index / 30
        # Side view: the ankles swing past each other, widest apart twice a second.
        swing = 0.12 * math.sin(2 * math.pi * stamp)
        points = [SimpleNamespace(x=0.5, y=0.5, visibility=1.0) for _ in range(33)]
        for side, sign in ((0, 1), (1, -1)):
            points[23 + side] = SimpleNamespace(x=0.5, y=0.4, visibility=1.0)
            points[25 + side] = SimpleNamespace(x=0.5 + sign * swing / 2, y=0.6, visibility=1.0)
            points[27 + side] = SimpleNamespace(x=0.5 + sign * swing, y=0.8, visibility=1.0)
        gait, events = stream.update(stamp, points)
        camera.add_frame(CameraFrame(stamp, gait.run_id, gait.legs_visible,
                                     'synthetic', stream.algorithm, gait.steps))
        for event in events:
            camera.add_step(CameraStep(event.stamp_s, event.run_id, event.event_id))
        if index % 3 == 0:
            seen = Seen(stamp, 1, -2.2 + 0.8 * stamp, 0.8, int(stamp * 2))
            session.update(seen)
    walk = None
    for index in range(1, 24):
        seen = Seen(6 + index / 10, 0, math.nan, math.nan, 12)
        result = session.update(seen)
        if result.ended:
            walk = result.ended
    if walk is None:
        raise RuntimeError('synthetic walk did not finish')
    metrics = camera.summarize(walk.start_time_s, walk.end_time_s, walk.moving_s)
    return SimpleNamespace(
        session_id='synthetic-demo', walk=walk.number, measured=walk.measured,
        duration_s=walk.duration_s, steps=walk.steps, cadence_spm=walk.cadence_spm,
        speed_mps=walk.speed_mps, stops=walk.stops, camera_valid=metrics.valid,
        camera_steps=metrics.steps, camera_cadence_spm=metrics.cadence_spm,
        camera_coverage=metrics.coverage, camera_model=metrics.model,
        camera_algorithm=metrics.algorithm)


if __name__ == '__main__':
    print(walk_payload(run_demo()))
