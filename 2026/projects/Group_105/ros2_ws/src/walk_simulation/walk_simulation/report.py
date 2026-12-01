"""
Compare a run with where the walker and the robot really were in the simulator.

This module has no ROS imports, so it can be tested without ROS.
"""

from dataclasses import dataclass
import math

import numpy as np

# The LiDAR is this far behind the middle of the robot; the tracker measures from the LiDAR.
LIDAR_BEHIND_M = 0.032
END_S = 1.0  # the lead at the end of a leg is the mean over this much time
HEADER = ('leg', 'time s', 'walker m/s', 'robot m/s', 'lead at end m', 'tracker off by m',
          'nearest m', 'seen %')


@dataclass(frozen=True)
class LegReport:
    """One leg of the scenario; NaN where nothing was measured."""

    leg: str
    duration_s: float
    walker_mps: float  # mean, along the path
    robot_mps: float
    lead_m: float  # how far the LiDAR is ahead of the walker, the way they last walked
    tracker_off_m: float  # largest difference between the tracker's position and the real one
    nearest_m: float  # smallest distance between the middles of the robot and the walker
    seen: float  # share of the tracker's messages that had the walker, 0 to 1


class Report:
    """Collects a run, the path along x, and reports on each leg."""

    def __init__(self):
        self._walker = []  # (time, x, y, leg)
        self._robot = []  # (time, x, y, yaw)
        self._states = []  # (time, position or NaN)

    def add_walker(self, stamp_s, x_m, y_m, leg):
        self._walker.append((stamp_s, x_m, y_m, leg))

    def add_robot(self, stamp_s, x_m, y_m, yaw_rad):
        self._robot.append((stamp_s, x_m, y_m, yaw_rad))

    def add_state(self, stamp_s, position_m):
        self._states.append((stamp_s, position_m))

    def legs(self):
        """Return a LegReport for each leg, in order; raise ValueError when too little was seen."""
        if len(self._walker) < 2 or len(self._robot) < 2:
            raise ValueError('no positions of the walker or the robot from the simulator')
        times = np.array([sample[0] for sample in self._walker])
        walker = np.array([sample[1:3] for sample in self._walker])
        names = np.array([sample[3] for sample in self._walker])
        robot_times, robot_x, robot_y, robot_yaw = np.array(self._robot).T
        robot_yaw = np.unwrap(robot_yaw)
        robot = np.column_stack((np.interp(times, robot_times, robot_x),
                                 np.interp(times, robot_times, robot_y)))
        yaw = np.interp(times, robot_times, robot_yaw)
        lidar_x = robot[:, 0] - LIDAR_BEHIND_M * np.cos(yaw)
        speeds = np.gradient(walker[:, 0], times)
        directions = _last_directions(speeds)

        states = np.array(self._states) if self._states else np.empty((0, 2))
        if len(states):
            # The tracker's position is positive to the left of the path's
            # direction seen from the robot: the walker behind is positive.
            real = np.interp(states[:, 0], times, lidar_x - walker[:, 0])
            off = np.abs(states[:, 1] - real * np.sign(np.cos(
                np.interp(states[:, 0], times, yaw))))

        reports = []
        for name in dict.fromkeys(names):
            here = names == name
            first, last = times[here][0], times[here][-1]
            duration = last - first
            at_end = here & (times >= last - END_S)
            leg_states = (states[:, 0] >= first) & (states[:, 0] <= last)
            seen = np.isfinite(states[leg_states, 1])
            reports.append(LegReport(
                str(name), float(duration),
                _rate(walker[here, 0], duration), _rate(robot[here, 0], duration),
                float(np.mean((lidar_x - walker[:, 0])[at_end] * directions[at_end])),
                float(np.nanmax(off[leg_states])) if seen.any() else math.nan,
                float(np.min(np.hypot(*(robot - walker)[here].T))),
                float(np.mean(seen)) if seen.size else math.nan))
        return reports


def _rate(values, duration):
    return float((values[-1] - values[0]) / duration) if duration > 0 else math.nan


def _last_directions(speeds):
    """Return the way the walker walks or last walked along the path: +1 or -1; 1 before."""
    direction, directions = 1.0, []
    for speed in speeds:
        if abs(speed) > 0.05:
            direction = math.copysign(1.0, speed)
        directions.append(direction)
    return np.array(directions)


def table(reports):
    """Return the reports as the lines of a table."""
    rows = [HEADER] + [(
        report.leg, f'{report.duration_s:.0f}', f'{report.walker_mps:+.2f}',
        f'{report.robot_mps:+.2f}', f'{report.lead_m:+.2f}', f'{report.tracker_off_m:.2f}',
        f'{report.nearest_m:.2f}', f'{100 * report.seen:.0f}') for report in reports]
    widths = [max(len(row[column]) for row in rows) for column in range(len(HEADER))]
    return ['  '.join(cell.ljust(width) if index == 0 else cell.rjust(width)
                      for index, (cell, width) in enumerate(zip(row, widths)))
            for row in rows]
