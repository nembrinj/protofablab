"""Log every camera step, the cadence, and each finished walk to CSV files.

Run in a sourced VM terminal next to the analysis (session.launch.py):

    python3 scripts/log_steps.py            # files in ~/gait_logs
    python3 scripts/log_steps.py --dir DIR

Writes, per run, with the start time in the file names:
- steps_<time>.csv   one row per camera step (from /gait/steps)
- cadence_<time>.csv one row per second: running step count and cadence (/gait/state)
- walks_<time>.csv   one row per finished walk, LiDAR and camera (/session/walk_summary)
"""

import argparse
import csv
from datetime import datetime
import math
from pathlib import Path

from gait_interfaces.msg import GaitState, StepEvent, WalkSummary
import rclpy
from rclpy.executors import ExternalShutdownException


def stamp_seconds(header):
    return header.stamp.sec + header.stamp.nanosec * 1e-9


def wall(seconds):
    return datetime.fromtimestamp(seconds).isoformat(timespec='milliseconds')


def number(value, digits=1):
    return '' if value is None or math.isnan(value) else round(value, digits)


class StepLogger:

    def __init__(self, node, directory):
        directory.mkdir(parents=True, exist_ok=True)
        start = datetime.now().strftime('%Y%m%d_%H%M%S')
        self._files = []
        self._steps = self._open(directory / f'steps_{start}.csv', [
            'time', 'stamp_s', 'step_no', 'foot', 'interval_s', 'step_cadence_spm',
            'rolling_cadence_spm', 'run_id', 'event_id', 'prominence'])
        self._cadence = self._open(directory / f'cadence_{start}.csv', [
            'time', 'stamp_s', 'steps', 'cadence_spm', 'legs_visible', 'pose_detected'])
        self._walks = self._open(directory / f'walks_{start}.csv', [
            'time', 'session_id', 'walk', 'measured', 'duration_s', 'lidar_steps',
            'lidar_cadence_spm', 'speed_mps', 'stops', 'camera_valid', 'camera_steps',
            'camera_cadence_spm', 'camera_coverage'])
        self._count = 0
        self._last_step = None
        self._last_sample = None
        self._rolling = math.nan
        node.create_subscription(StepEvent, '/gait/steps', self._on_step, 100)
        node.create_subscription(GaitState, '/gait/state', self._on_state, 10)
        node.create_subscription(WalkSummary, '/session/walk_summary', self._on_walk, 10)
        print(f'Logging to {directory}/*_{start}.csv; Ctrl+C to stop', flush=True)

    def _open(self, path, columns):
        handle = path.open('w', newline='')
        self._files.append(handle)
        writer = csv.writer(handle)
        writer.writerow(columns)
        handle.flush()
        return handle, writer

    @staticmethod
    def _write(target, row):
        handle, writer = target
        writer.writerow(row)
        handle.flush()

    def _on_step(self, message):
        time_s = stamp_seconds(message.header)
        self._count += 1
        interval = None if self._last_step is None else time_s - self._last_step
        # A gap of more than 2 s is a pause, not one slow step.
        step_cadence = 60.0 / interval if interval and interval < 2.0 else None
        self._last_step = time_s
        self._write(self._steps, [
            wall(time_s), f'{time_s:.3f}', self._count, message.foot,
            number(interval, 3), number(step_cadence), number(self._rolling),
            message.run_id, message.event_id, number(message.prominence, 3)])
        print(f'{wall(time_s)}  step {self._count:4d}  foot {message.foot or "-"}  '
              f'cadence {number(self._rolling) or "-"} spm', flush=True)

    def _on_state(self, message):
        self._rolling = message.cadence_spm
        time_s = stamp_seconds(message.header)
        if self._last_sample is not None and time_s - self._last_sample < 1.0:
            return
        self._last_sample = time_s
        self._write(self._cadence, [
            wall(time_s), f'{time_s:.3f}', message.steps, number(message.cadence_spm),
            message.legs_visible, message.pose_detected])

    def _on_walk(self, message):
        self._write(self._walks, [
            wall(stamp_seconds(message.header)), message.session_id, message.walk,
            message.measured, number(message.duration_s), message.steps,
            number(message.cadence_spm), number(message.speed_mps, 2), message.stops,
            message.camera_valid, message.camera_steps,
            number(message.camera_cadence_spm), number(message.camera_coverage, 2)])
        print(f'Walk {message.walk} done: LiDAR {message.steps} steps, '
              f'{number(message.cadence_spm) or "-"} spm; camera {message.camera_steps} '
              f'steps, {number(message.camera_cadence_spm) or "-"} spm', flush=True)

    def close(self):
        for handle in self._files:
            handle.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--dir', type=Path, default=Path.home() / 'gait_logs')
    args = parser.parse_args()
    rclpy.init()
    node = rclpy.create_node('step_logger')
    logger = StepLogger(node, args.dir.expanduser())
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        logger.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
