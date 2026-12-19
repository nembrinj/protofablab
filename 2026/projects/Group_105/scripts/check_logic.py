"""Run shared camera/LiDAR/session tests on one computer without ROS."""

import importlib.util
from pathlib import Path
import sys


def main():
    """Discover pure logic tests, reporting optional camera dependencies explicitly."""
    root = Path(__file__).resolve().parents[1]
    src = root / 'ros2_ws' / 'src'
    camera = root / 'walk_analysis_with_camera'
    sys.path[:0] = [str(camera / 'src')] + [
        str(src / name) for name in
        ('gait_monitor', 'lidar_person_tracker', 'walk_session', 'session_reporter',
         'walker_follower', 'drive_guard', 'walk_simulation',
         'drive_to_spot')]
    try:
        import pytest
    except ImportError:
        raise SystemExit('Install test dependencies: python -m pip install numpy pytest')
    tests = [str(camera / 'tests' / 'test_cadence.py'),
             str(camera / 'tests' / 'test_streaming.py')]
    if importlib.util.find_spec('cv2') is not None:
        tests += [str(camera / 'tests' / name) for name in
                  ('test_foot_motion.py', 'test_video_steps.py')]
    if all(importlib.util.find_spec(name) is not None for name in ('cv2', 'mediapipe')):
        tests += [str(camera / 'tests' / name) for name in
                  ('test_pose_models.py', 'test_tracking.py')]
    else:
        print('Skipping some camera tests: OpenCV and/or MediaPipe are not installed.',
              flush=True)
    tests += [str(path) for path in sorted(src.glob('*/test/test_*.py'))
              if path.name not in ('test_flake8.py', 'test_pep257.py')]
    # With ROS sourced, its launch_testing plugin imports each test file itself,
    # ignoring importlib mode, so two packages' test_view.py clash. These tests
    # need no launch_testing; colcon test runs the launch tests.
    return pytest.main(['-q', '--import-mode=importlib', '-p', 'no:cacheprovider',
                        '-p', 'no:launch_testing', '-p', 'no:launch_ros', *tests])


if __name__ == '__main__':
    sys.dont_write_bytecode = True
    sys.exit(main())
